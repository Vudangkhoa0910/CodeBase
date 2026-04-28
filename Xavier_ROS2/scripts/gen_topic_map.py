#!/usr/bin/env python3
"""
gen_topic_map.py — Auto-generate topic map from ROS2 Python source files.

Scans all *.py files in the workspace for create_subscription and create_publisher calls,
builds a topic reference table, and writes to prompts/PromptV11/02_TOPICS_MAP.md

Usage:
    python3 scripts/gen_topic_map.py [workspace_root]

    workspace_root defaults to the directory containing this script's parent.
"""

import os
import re
import sys
from pathlib import Path
from datetime import datetime

# ── Config ────────────────────────────────────────────────────────────────────

EXCLUDE_DIRS = {
    'build', 'install', 'log', 'logs', '__pycache__',
    '.git', 'docker', 'trt_cache'
}

# Regex patterns for ROS2 Python topic detection
PUB_PATTERN = re.compile(
    r'create_publisher\s*\(\s*'
    r'(?P<type>[\w\.]+)\s*,\s*'
    r'(?:[\w\.]+\s*,\s*)?'  # optional remapping
    r'["\'](?P<topic>[^"\']+)["\']',
    re.MULTILINE
)

SUB_PATTERN = re.compile(
    r'create_subscription\s*\(\s*'
    r'(?P<type>[\w\.]+)\s*,\s*'
    r'["\'](?P<topic>[^"\']+)["\']',
    re.MULTILINE
)

# Also catch variable-based topics (common pattern: ros_topics.get("key", "/default"))
SUB_VAR_PATTERN = re.compile(
    r'create_subscription\s*\(\s*'
    r'(?P<type>[\w\.]+)\s*,\s*'
    r'ros_topics\.get\s*\(\s*["\'][\w_]+["\'],\s*["\'](?P<topic>[^"\']+)["\']',
    re.MULTILINE
)
PUB_VAR_PATTERN = re.compile(
    r'create_publisher\s*\(\s*'
    r'(?P<type>[\w\.]+)\s*,\s*'
    r'ros_topics\.get\s*\(\s*["\'][\w_]+["\'],\s*["\'](?P<topic>[^"\']+)["\']',
    re.MULTILINE
)


def find_package_name(file_path: Path, workspace_root: Path) -> str:
    """Determine package name from file path."""
    try:
        rel = file_path.relative_to(workspace_root)
        parts = rel.parts
        # First directory is package name
        if len(parts) > 0:
            return parts[0]
    except ValueError:
        pass
    return file_path.parent.name


def scan_file(file_path: Path, workspace_root: Path) -> list[dict]:
    """Scan a single Python file for topic usage."""
    results = []
    try:
        content = file_path.read_text(encoding='utf-8', errors='ignore')
    except Exception:
        return results

    package = find_package_name(file_path, workspace_root)
    rel_path = str(file_path.relative_to(workspace_root))

    # Publishers
    for pattern in [PUB_PATTERN, PUB_VAR_PATTERN]:
        for match in pattern.finditer(content):
            results.append({
                'dir': 'PUB',
                'topic': match.group('topic'),
                'type': match.group('type'),
                'package': package,
                'file': rel_path,
            })

    # Subscribers
    for pattern in [SUB_PATTERN, SUB_VAR_PATTERN]:
        for match in pattern.finditer(content):
            results.append({
                'dir': 'SUB',
                'topic': match.group('topic'),
                'type': match.group('type'),
                'package': package,
                'file': rel_path,
            })

    return results


def scan_workspace(workspace_root: Path) -> list[dict]:
    """Scan all Python files in workspace."""
    all_entries = []

    for py_file in sorted(workspace_root.rglob('*.py')):
        # Skip excluded directories
        skip = False
        for part in py_file.parts:
            if part in EXCLUDE_DIRS:
                skip = True
                break
        if skip:
            continue

        entries = scan_file(py_file, workspace_root)
        all_entries.extend(entries)

    return all_entries


def build_topic_table(entries: list[dict]) -> dict:
    """
    Build topic → {publishers, subscribers} mapping.
    Returns dict[topic] = {'type': str, 'publishers': [pkg], 'subscribers': [pkg]}
    """
    table = {}

    for entry in entries:
        topic = entry['topic']
        if topic not in table:
            table[topic] = {
                'type': entry['type'],
                'publishers': [],
                'subscribers': [],
            }
        else:
            # Update type if it's more specific
            if entry['type'] not in ('None', '') and table[topic]['type'] in ('None', ''):
                table[topic]['type'] = entry['type']

        pkg = entry['package']
        if entry['dir'] == 'PUB' and pkg not in table[topic]['publishers']:
            table[topic]['publishers'].append(pkg)
        elif entry['dir'] == 'SUB' and pkg not in table[topic]['subscribers']:
            table[topic]['subscribers'].append(pkg)

    return table


def generate_markdown(table: dict, workspace_root: Path) -> str:
    """Generate markdown content."""
    now = datetime.now().strftime('%Y-%m-%d %H:%M')

    lines = [
        f"# 02 — Topics Map",
        f"",
        f"> Auto-generated on {now} by `scripts/gen_topic_map.py`",
        f"> Re-run after adding/changing topics: `python3 scripts/gen_topic_map.py`",
        f"",
        f"## All Topics",
        f"",
        f"| Topic | Type | Publishers | Subscribers |",
        f"|-------|------|------------|-------------|",
    ]

    for topic in sorted(table.keys()):
        info = table[topic]
        msg_type = info['type']
        pubs = ', '.join(info['publishers']) if info['publishers'] else '—'
        subs = ', '.join(info['subscribers']) if info['subscribers'] else '—'
        lines.append(f"| `{topic}` | {msg_type} | {pubs} | {subs} |")

    lines += [
        "",
        "## Topics by Package",
        "",
    ]

    # Group by package
    pkg_topics: dict[str, dict] = {}
    for topic, info in table.items():
        for pkg in info['publishers']:
            if pkg not in pkg_topics:
                pkg_topics[pkg] = {'pub': [], 'sub': []}
            pkg_topics[pkg]['pub'].append(topic)
        for pkg in info['subscribers']:
            if pkg not in pkg_topics:
                pkg_topics[pkg] = {'pub': [], 'sub': []}
            pkg_topics[pkg]['sub'].append(topic)

    for pkg in sorted(pkg_topics.keys()):
        info = pkg_topics[pkg]
        lines.append(f"### `{pkg}`")
        if info['pub']:
            lines.append(f"**Publishes:** {', '.join(f'`{t}`' for t in sorted(info['pub']))}")
        if info['sub']:
            lines.append(f"**Subscribes:** {', '.join(f'`{t}`' for t in sorted(info['sub']))}")
        lines.append("")

    return '\n'.join(lines)


def main():
    # Determine workspace root
    if len(sys.argv) > 1:
        workspace_root = Path(sys.argv[1]).resolve()
    else:
        # Default: parent of this script's directory (scripts/ → workspace root)
        workspace_root = Path(__file__).resolve().parent.parent
        # If script is at workspace root level, use its directory
        if not (workspace_root / 'cargobot_msgs').exists():
            workspace_root = Path(__file__).resolve().parent

    if not workspace_root.exists():
        print(f"ERROR: Workspace root not found: {workspace_root}")
        sys.exit(1)

    print(f"Scanning: {workspace_root}")

    entries = scan_workspace(workspace_root)
    print(f"Found {len(entries)} topic references in Python files")

    table = build_topic_table(entries)
    print(f"Unique topics: {len(table)}")

    markdown = generate_markdown(table, workspace_root)

    # Output path
    output_path = workspace_root / 'prompts' / 'PromptV11' / '02_TOPICS_MAP.md'
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(markdown, encoding='utf-8')

    print(f"Written: {output_path}")
    print(f"\nTop publishers:")
    for topic, info in sorted(table.items()):
        if info['publishers']:
            print(f"  {topic:50s} ← {', '.join(info['publishers'])}")


if __name__ == '__main__':
    main()
