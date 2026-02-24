#!/bin/bash
# =============================================================================
# Control Algorithms Library - Complete Test Suite Runner (Bash)
# =============================================================================
# This script builds the project, runs all unit tests, and generates
# test coverage reports and comprehensive test summaries.
#
# Usage:
#   ./run_all_tests.sh [options]
#
# Options:
#   --build-type <Debug|Release>  Build configuration (default: Debug)
#   --coverage                    Generate code coverage reports
#   --verbose                     Show detailed test output
#   --help                        Show this help message
# =============================================================================

set -e  # Exit on error

# Color output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

# Default configuration
BUILD_TYPE="Debug"
COVERAGE=false
VERBOSE=false

# Parse command line arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        --build-type)
            BUILD_TYPE="$2"
            shift 2
            ;;
        --coverage)
            COVERAGE=true
            shift
            ;;
        --verbose)
            VERBOSE=true
            shift
            ;;
        --help)
            echo "Usage: $0 [options]"
            echo ""
            echo "Options:"
            echo "  --build-type <Debug|Release>  Build configuration (default: Debug)"
            echo "  --coverage                    Generate code coverage reports"
            echo "  --verbose                     Show detailed test output"
            echo "  --help                        Show this help message"
            exit 0
            ;;
        *)
            echo "Unknown option: $1"
            echo "Use --help for usage information"
            exit 1
            ;;
    esac
done

# Configuration
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$PROJECT_ROOT/build"
TEST_RESULTS_DIR="$PROJECT_ROOT/test_results"
COVERAGE_DIR="$TEST_RESULTS_DIR/coverage"
TIMESTAMP=$(date +"%Y-%m-%d_%H-%M-%S")
TEST_REPORT="$TEST_RESULTS_DIR/test_report_$TIMESTAMP.txt"

# Create results directory
mkdir -p "$TEST_RESULTS_DIR"

# Initialize test results
total_tests=0
passed_tests=0
failed_tests=0
declare -a failed_test_names

echo -e "${CYAN}==========================================${NC}"
echo -e "${CYAN}Control Algorithms Library - Test Suite${NC}"
echo -e "${CYAN}==========================================${NC}"
echo -e "${CYAN}Build Type: $BUILD_TYPE${NC}"
echo -e "${CYAN}Coverage:   $COVERAGE${NC}"
echo -e "${CYAN}Timestamp:  $TIMESTAMP${NC}"
echo -e "${CYAN}==========================================${NC}"
echo ""

# Start test report
cat > "$TEST_REPORT" << EOF
Control Algorithms Library - Test Report
=========================================
Generated: $(date +"%Y-%m-%d %H:%M:%S")
Build Type: $BUILD_TYPE
Coverage Enabled: $COVERAGE

EOF

# Step 1: Build the project
echo -e "${CYAN}[1/4] Building project...${NC}"
echo "" >> "$TEST_REPORT"
echo "Build Phase" >> "$TEST_REPORT"
echo "===========" >> "$TEST_REPORT"

# Configure CMake
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

CMAKE_ARGS=(
    ".."
    "-DCAL_BUILD_TESTS=ON"
)

if [ "$COVERAGE" = true ]; then
    CMAKE_ARGS+=("-DCMAKE_BUILD_TYPE=Debug")
    CMAKE_ARGS+=("-DCMAKE_C_FLAGS=--coverage")
    CMAKE_ARGS+=("-DCMAKE_EXE_LINKER_FLAGS=--coverage")
else
    CMAKE_ARGS+=("-DCMAKE_BUILD_TYPE=$BUILD_TYPE")
fi

echo "  Configuring CMake..."
if ! cmake "${CMAKE_ARGS[@]}" >> "$TEST_REPORT" 2>&1; then
    echo -e "${RED}✗ CMake configuration failed!${NC}"
    echo "See $TEST_REPORT for details"
    exit 1
fi

echo "  Building..."
if ! cmake --build . --config "$BUILD_TYPE" >> "$TEST_REPORT" 2>&1; then
    echo -e "${RED}✗ Build failed!${NC}"
    echo "See $TEST_REPORT for details"
    exit 1
fi

echo -e "${GREEN}✓ Build successful${NC}"
echo "Build Status: SUCCESS" >> "$TEST_REPORT"

cd "$PROJECT_ROOT"

# Step 2: Run all unit tests
echo -e "\n${CYAN}[2/4] Running unit tests...${NC}"
echo "" >> "$TEST_REPORT"
echo "Unit Tests" >> "$TEST_REPORT"
echo "==========" >> "$TEST_REPORT"

# Find all test executables
test_executables=()

# Check common test locations
test_locations=(
    "$BUILD_DIR/tests"
    "$BUILD_DIR/tests/$BUILD_TYPE"
    "$BUILD_DIR/$BUILD_TYPE"
)

for location in "${test_locations[@]}"; do
    if [ -d "$location" ]; then
        while IFS= read -r -d '' test_exe; do
            if [ -x "$test_exe" ]; then
                test_executables+=("$test_exe")
            fi
        done < <(find "$location" -maxdepth 1 -name "test_*" -type f -print0 2>/dev/null)
    fi
done

if [ ${#test_executables[@]} -eq 0 ]; then
    echo -e "${YELLOW}⚠ No test executables found!${NC}"
    echo "No test executables found" >> "$TEST_REPORT"
else
    echo "  Found ${#test_executables[@]} test executable(s)"
    echo "" >> "$TEST_REPORT"
    
    for test_exe in "${test_executables[@]}"; do
        test_name=$(basename "$test_exe")
        ((total_tests++))
        
        echo -n "  Running $test_name..."
        
        if [ "$VERBOSE" = true ]; then
            echo "" >> "$TEST_REPORT"
            echo "[$test_name]" >> "$TEST_REPORT"
            test_output=$("$test_exe" 2>&1)
            test_exit_code=$?
            echo "$test_output" >> "$TEST_REPORT"
            echo "$test_output"
        else
            test_output=$("$test_exe" 2>&1)
            test_exit_code=$?
        fi
        
        if [ $test_exit_code -eq 0 ]; then
            echo -e " ${GREEN}✓ PASSED${NC}"
            ((passed_tests++))
            echo "[$test_name] PASSED" >> "$TEST_REPORT"
        else
            echo -e " ${RED}✗ FAILED${NC}"
            ((failed_tests++))
            failed_test_names+=("$test_name")
            echo "[$test_name] FAILED (exit code: $test_exit_code)" >> "$TEST_REPORT"
            
            # Always show output for failed tests
            if [ "$VERBOSE" = false ]; then
                echo "$test_output" >> "$TEST_REPORT"
            fi
        fi
        
        echo "" >> "$TEST_REPORT"
    done
fi

# Step 3: Run property-based tests (if any exist)
echo -e "\n${CYAN}[3/4] Checking for property-based tests...${NC}"
echo "" >> "$TEST_REPORT"
echo "Property-Based Tests" >> "$TEST_REPORT"
echo "=====================" >> "$TEST_REPORT"

property_test_dir="$PROJECT_ROOT/tests/property"
if [ -d "$property_test_dir" ]; then
    echo "  Property test directory found"
    echo "Property test directory exists but no tests implemented yet" >> "$TEST_REPORT"
else
    echo "  No property tests found (directory does not exist)"
    echo "No property-based tests found" >> "$TEST_REPORT"
fi

# Step 4: Generate coverage report (if requested)
if [ "$COVERAGE" = true ]; then
    echo -e "\n${CYAN}[4/4] Generating coverage report...${NC}"
    echo "" >> "$TEST_REPORT"
    echo "Coverage Report" >> "$TEST_REPORT"
    echo "===============" >> "$TEST_REPORT"
    
    # Check if gcov is available
    if command -v gcov &> /dev/null; then
        echo "  Collecting coverage data with gcov..."
        
        mkdir -p "$COVERAGE_DIR"
        
        # Find all .gcda files
        gcda_files=$(find "$BUILD_DIR" -name "*.gcda" 2>/dev/null)
        
        if [ -n "$gcda_files" ]; then
            gcda_count=$(echo "$gcda_files" | wc -l)
            echo "  Found $gcda_count coverage data file(s)"
            
            # Run gcov on each file
            while IFS= read -r gcda; do
                gcda_dir=$(dirname "$gcda")
                (cd "$gcda_dir" && gcov "$gcda" &> /dev/null)
            done <<< "$gcda_files"
            
            # Try to generate HTML report with lcov if available
            if command -v lcov &> /dev/null && command -v genhtml &> /dev/null; then
                echo "  Generating HTML coverage report with lcov..."
                
                lcov_info="$COVERAGE_DIR/coverage.info"
                lcov --capture --directory "$BUILD_DIR" --output-file "$lcov_info" &> /dev/null
                lcov --remove "$lcov_info" '*/tests/*' '*/unity/*' --output-file "$lcov_info" &> /dev/null
                genhtml "$lcov_info" --output-directory "$COVERAGE_DIR" &> /dev/null
                
                echo -e "  ${GREEN}✓ Coverage report generated: $COVERAGE_DIR/index.html${NC}"
                echo "Coverage report generated at: $COVERAGE_DIR/index.html" >> "$TEST_REPORT"
            else
                echo -e "  ${YELLOW}⚠ lcov/genhtml not found, HTML report not generated${NC}"
                echo "gcov data collected, but lcov not available for HTML report" >> "$TEST_REPORT"
            fi
        else
            echo -e "  ${YELLOW}⚠ No coverage data files found${NC}"
            echo "No coverage data files (.gcda) found" >> "$TEST_REPORT"
        fi
    else
        echo -e "  ${YELLOW}⚠ gcov not found, coverage report not generated${NC}"
        echo "  Install gcov/lcov to enable coverage reporting"
        echo "gcov not available - install gcc with gcov support" >> "$TEST_REPORT"
    fi
else
    echo -e "\n${CYAN}[4/4] Skipping coverage report (not requested)${NC}"
fi

# Generate summary
echo -e "\n${CYAN}==========================================${NC}"
echo -e "${CYAN}Test Summary${NC}"
echo -e "${CYAN}==========================================${NC}"

echo "" >> "$TEST_REPORT"
echo "Test Summary" >> "$TEST_REPORT"
echo "============" >> "$TEST_REPORT"

success_rate=0
if [ $total_tests -gt 0 ]; then
    success_rate=$(awk "BEGIN {printf \"%.2f\", ($passed_tests / $total_tests) * 100}")
fi

summary="Total Tests:  $total_tests
Passed:       $passed_tests
Failed:       $failed_tests
Success Rate: ${success_rate}%"

echo "$summary"
echo "$summary" >> "$TEST_REPORT"

if [ $failed_tests -gt 0 ]; then
    echo -e "\n${RED}Failed Tests:${NC}"
    echo "" >> "$TEST_REPORT"
    echo "Failed Tests:" >> "$TEST_REPORT"
    for failed in "${failed_test_names[@]}"; do
        echo -e "  ${RED}- $failed${NC}"
        echo "  - $failed" >> "$TEST_REPORT"
    done
fi

echo -e "\n${CYAN}==========================================${NC}"
echo -e "${CYAN}Test report saved to: $TEST_REPORT${NC}"
echo -e "${CYAN}==========================================${NC}"

# Exit with appropriate code
if [ $failed_tests -gt 0 ]; then
    exit 1
else
    exit 0
fi
