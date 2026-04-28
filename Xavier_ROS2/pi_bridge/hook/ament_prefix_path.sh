# Get this package's prefix path dynamically
AMENT_CURRENT_PREFIX=$(builtin cd "$(dirname "${BASH_SOURCE[0]}")/../../.." > /dev/null && pwd)
export AMENT_PREFIX_PATH="$AMENT_CURRENT_PREFIX:$AMENT_PREFIX_PATH"
