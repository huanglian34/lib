#!/bin/bash
# =============================================================================
# Quick Test Runner - Runs tests without rebuilding
# =============================================================================
# This script runs existing test executables without rebuilding the project.
# Use this for quick test runs after the project has already been built.
#
# Usage:
#   ./run_tests_only.sh [--verbose]
# =============================================================================

set -e

# Color output
RED='\033[0;31m'
GREEN='\033[0;32m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

VERBOSE=false

# Parse arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        --verbose)
            VERBOSE=true
            shift
            ;;
        *)
            echo "Unknown option: $1"
            echo "Usage: $0 [--verbose]"
            exit 1
            ;;
    esac
done

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$PROJECT_ROOT/build"

if [ ! -d "$BUILD_DIR" ]; then
    echo -e "${RED}Build directory not found. Please run ./run_all_tests.sh first to build the project.${NC}"
    exit 1
fi

echo -e "${CYAN}Running tests with CTest...${NC}"
echo ""

cd "$BUILD_DIR"

if [ "$VERBOSE" = true ]; then
    ctest --output-on-failure -C Debug --verbose
else
    ctest --output-on-failure -C Debug
fi

exit_code=$?

if [ $exit_code -eq 0 ]; then
    echo -e "\n${GREEN}✓ All tests passed!${NC}"
else
    echo -e "\n${RED}✗ Some tests failed. See output above for details.${NC}"
fi

exit $exit_code
