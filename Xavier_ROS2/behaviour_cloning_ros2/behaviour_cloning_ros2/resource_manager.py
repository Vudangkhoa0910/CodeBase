#!/usr/bin/env python3
"""
Resource Manager — CPU affinity & process priority for Bulldog01 Jetson Xavier NX.

Jetson Xavier NX: 6 ARM Carmel cores (0-5)
Phân vùng CPU khi chạy chung AI + nhúng:

  Cores 0-1 : Embedded (IMU, GPS, NTRIP, LiDAR, x_scout, serial drivers)
  Cores 2-3 : Middleware (EKF, robot_management C++, safety, route_planning, MQTT, logs)
  Cores 4-5 : AI dedicated (RTSP reader, preprocess, inference, ROS2 subscribers)

Hiệu quả:
  - AI luôn có 2 cores riêng, không bị context-switch bởi ~15 node nhúng/middleware
  - Embedded/middleware chia 4 cores (0-3) — đủ cho I/O-bound serial + C++ nodes
  - Inference thread có real-time priority (SCHED_FIFO) → preempt mọi thread khác trên core
  - RTSP reader + preprocess chạy song song trên core riêng

Usage:
    from behaviour_cloning_ros2.resource_manager import apply_ai_affinity, pin_thread_to_core

    # In __init__ of AI node:
    apply_ai_affinity()  # pin process to cores 4-5

    # For inference thread:
    pin_thread_to_core(5, realtime=True)  # pin to core 5 with SCHED_FIFO
"""

import os
import ctypes
import logging

logger = logging.getLogger(__name__)

# ============================================================================
# CPU core assignments for Jetson Xavier NX (6 cores: 0-5)
# ============================================================================
# Adjust these if running on Jetson AGX Xavier (8 cores) or AGX Orin (12 cores)
TOTAL_CORES = os.cpu_count() or 6

if TOTAL_CORES >= 8:
    # Jetson AGX Xavier / Orin: 8+ cores
    AI_CORES        = {4, 5, 6, 7}    # 4 cores for AI
    MIDDLEWARE_CORES = {2, 3}           # 2 cores for middleware
    EMBEDDED_CORES  = {0, 1}           # 2 cores for embedded
elif TOTAL_CORES >= 6:
    # Jetson Xavier NX: 6 cores
    AI_CORES        = {4, 5}           # 2 dedicated cores for AI
    MIDDLEWARE_CORES = {2, 3}           # 2 cores for middleware
    EMBEDDED_CORES  = {0, 1}           # 2 cores for embedded
else:
    # Fallback: 4 cores or less — no isolation
    AI_CORES        = set(range(TOTAL_CORES))
    MIDDLEWARE_CORES = set(range(TOTAL_CORES))
    EMBEDDED_CORES  = set(range(TOTAL_CORES))

# Thread-specific pinning within AI process
AI_INFERENCE_CORE   = max(AI_CORES)                       # highest core for inference
AI_PREPROCESS_CORE  = min(AI_CORES)                       # lowest AI core for preprocess
AI_READER_CORE      = min(AI_CORES)                       # RTSP reader shares with preprocess


def _set_cpu_affinity(pid: int, cores: set) -> bool:
    """Set CPU affinity for a process using os.sched_setaffinity."""
    try:
        os.sched_setaffinity(pid, cores)
        actual = os.sched_getaffinity(pid)
        logger.info(f'CPU affinity pid={pid}: requested={sorted(cores)} actual={sorted(actual)}')
        return actual == cores
    except (OSError, PermissionError) as e:
        logger.warning(f'Failed to set CPU affinity pid={pid} cores={sorted(cores)}: {e}')
        return False


def _set_thread_affinity(cores: set) -> bool:
    """Set CPU affinity for the CURRENT thread using pthread_setaffinity_np.
    
    os.sched_setaffinity(0, ...) sets PROCESS affinity, not per-thread.
    For per-thread pinning, we need pthread_setaffinity_np via ctypes.
    """
    try:
        libc = ctypes.CDLL('libc.so.6', use_errno=True)
        
        # cpu_set_t = 128 bytes on aarch64 (1024 CPUs max)
        CPU_SET_SIZE = 128
        cpu_set = (ctypes.c_ubyte * CPU_SET_SIZE)()
        
        # Set bits for requested cores
        for core in cores:
            byte_idx = core // 8
            bit_idx  = core % 8
            if byte_idx < CPU_SET_SIZE:
                cpu_set[byte_idx] |= (1 << bit_idx)
        
        # pthread_self() → tid
        libc.pthread_self.restype = ctypes.c_ulong
        tid = libc.pthread_self()
        
        # pthread_setaffinity_np(tid, sizeof(cpu_set_t), &cpu_set)
        ret = libc.pthread_setaffinity_np(
            ctypes.c_ulong(tid),
            ctypes.c_size_t(CPU_SET_SIZE),
            ctypes.byref(cpu_set)
        )
        
        if ret == 0:
            logger.info(f'Thread affinity set: tid={tid} cores={sorted(cores)}')
            return True
        else:
            errno = ctypes.get_errno()
            logger.warning(f'pthread_setaffinity_np failed: ret={ret} errno={errno}')
            return False
    except Exception as e:
        logger.warning(f'Thread affinity failed: {e}')
        return False


def _set_thread_priority(priority: int = 50, policy: str = 'FIFO') -> bool:
    """Set real-time scheduling priority for the current thread.
    
    SCHED_FIFO: thread runs until it blocks (no timeslice preemption)
    → guarantees inference thread preempts all normal threads when ready.
    
    Requires CAP_SYS_NICE or running as root (Docker --privileged provides this).
    
    Args:
        priority: RT priority 1-99 (higher = more urgent). 50 is reasonable for inference.
        policy: 'FIFO' or 'RR'
    """
    try:
        SCHED_FIFO = 1
        SCHED_RR   = 2
        sched_policy = SCHED_FIFO if policy == 'FIFO' else SCHED_RR
        
        libc = ctypes.CDLL('libc.so.6', use_errno=True)
        
        # struct sched_param { int sched_priority; }
        class SchedParam(ctypes.Structure):
            _fields_ = [('sched_priority', ctypes.c_int)]
        
        param = SchedParam(sched_priority=priority)
        
        # sched_setscheduler(0, policy, &param) — 0 = calling thread
        ret = libc.sched_setscheduler(
            ctypes.c_int(0),
            ctypes.c_int(sched_policy),
            ctypes.byref(param)
        )
        
        if ret == 0:
            logger.info(f'RT priority set: policy={policy} priority={priority}')
            return True
        else:
            errno = ctypes.get_errno()
            logger.warning(f'sched_setscheduler failed: ret={ret} errno={errno}')
            return False
    except Exception as e:
        logger.warning(f'RT priority failed: {e}')
        return False


def _set_nice(nice_value: int) -> bool:
    """Set nice value for the current process. Lower = higher priority.
    
    -20 = highest priority, 19 = lowest.
    Requires root/CAP_SYS_NICE for negative values.
    """
    try:
        os.nice(nice_value - os.nice(0))   # nice() adds, so subtract current
        logger.info(f'Nice value set to {nice_value}')
        return True
    except (OSError, PermissionError) as e:
        # Fallback: try setting directly
        try:
            current = os.nice(0)
            delta = nice_value - current
            if delta < 0:
                os.nice(delta)
            logger.info(f'Nice value adjusted by {delta}')
            return True
        except Exception:
            logger.warning(f'Failed to set nice value {nice_value}: {e}')
            return False


# ============================================================================
# Public API
# ============================================================================

def apply_ai_affinity(ros_logger=None) -> bool:
    """Pin the current AI process to AI_CORES. Call once at node startup.
    
    Also sets nice -10 for the process (higher priority than embedded nodes).
    
    Returns True if affinity was set successfully.
    """
    _log = ros_logger.info if ros_logger else logger.info
    _warn = ros_logger.warn if ros_logger else logger.warning
    
    pid = os.getpid()
    _log(f'[RESOURCE] Applying AI affinity: pid={pid} cores={sorted(AI_CORES)} '
         f'(total_cores={TOTAL_CORES})')
    
    success = _set_cpu_affinity(pid, AI_CORES)
    
    if success:
        _log(f'[RESOURCE] AI process pinned to cores {sorted(AI_CORES)}')
    else:
        _warn(f'[RESOURCE] Could not pin AI to cores {sorted(AI_CORES)} — running on all cores')
    
    # Set nice -10 for AI process (higher priority than default 0)
    try:
        current_nice = os.nice(0)
        target_nice = -10
        delta = target_nice - current_nice
        if delta != 0:
            os.nice(delta)
            _log(f'[RESOURCE] AI process nice: {current_nice} → {os.nice(0)}')
    except Exception as e:
        _warn(f'[RESOURCE] Could not set nice value: {e}')
    
    return success


def pin_thread_to_core(core: int, realtime: bool = False, 
                        rt_priority: int = 50, ros_logger=None) -> bool:
    """Pin the CURRENT thread to a specific core. Call from within the target thread.
    
    Args:
        core: CPU core number to pin to
        realtime: If True, also set SCHED_FIFO real-time priority
        rt_priority: RT priority (1-99) if realtime=True
        ros_logger: Optional ROS2 logger for output
    
    Returns True if all requested settings were applied.
    """
    _log = ros_logger.info if ros_logger else logger.info
    _warn = ros_logger.warn if ros_logger else logger.warning
    
    success = _set_thread_affinity({core})
    if success:
        _log(f'[RESOURCE] Thread pinned to core {core}')
    else:
        _warn(f'[RESOURCE] Could not pin thread to core {core}')
    
    if realtime:
        rt_ok = _set_thread_priority(priority=rt_priority, policy='FIFO')
        if rt_ok:
            _log(f'[RESOURCE] Thread RT priority: SCHED_FIFO prio={rt_priority}')
        else:
            _warn(f'[RESOURCE] Could not set RT priority (need --privileged or CAP_SYS_NICE)')
            success = False
    
    return success


def pin_thread_to_cores(cores: set, ros_logger=None) -> bool:
    """Pin the CURRENT thread to a set of cores."""
    _log = ros_logger.info if ros_logger else logger.info
    _warn = ros_logger.warn if ros_logger else logger.warning
    
    success = _set_thread_affinity(cores)
    if success:
        _log(f'[RESOURCE] Thread pinned to cores {sorted(cores)}')
    else:
        _warn(f'[RESOURCE] Could not pin thread to cores {sorted(cores)}')
    return success


def get_core_layout() -> dict:
    """Return the current CPU core layout for diagnostics."""
    return {
        'total_cores': TOTAL_CORES,
        'ai_cores': sorted(AI_CORES),
        'middleware_cores': sorted(MIDDLEWARE_CORES),
        'embedded_cores': sorted(EMBEDDED_CORES),
        'ai_inference_core': AI_INFERENCE_CORE,
        'ai_preprocess_core': AI_PREPROCESS_CORE,
    }


def apply_embedded_affinity(ros_logger=None) -> bool:
    """Pin current embedded process to EMBEDDED_CORES. 
    Call from embedded node wrapper scripts."""
    _log = ros_logger.info if ros_logger else logger.info
    pid = os.getpid()
    success = _set_cpu_affinity(pid, EMBEDDED_CORES)
    if success:
        _log(f'[RESOURCE] Embedded process pid={pid} pinned to cores {sorted(EMBEDDED_CORES)}')
    return success


def apply_middleware_affinity(ros_logger=None) -> bool:
    """Pin current middleware process to MIDDLEWARE_CORES.
    Call from middleware node wrapper scripts."""
    _log = ros_logger.info if ros_logger else logger.info
    pid = os.getpid()
    success = _set_cpu_affinity(pid, MIDDLEWARE_CORES)
    if success:
        _log(f'[RESOURCE] Middleware process pid={pid} pinned to cores {sorted(MIDDLEWARE_CORES)}')
    return success
