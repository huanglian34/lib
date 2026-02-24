#!/usr/bin/env pwsh
# =============================================================================
# Control Algorithms Library - Complete Test Suite Runner (PowerShell)
# =============================================================================
# This script builds the project, runs all unit tests, and generates
# test coverage reports and comprehensive test summaries.
#
# Usage:
#   .\run_all_tests.ps1 [-BuildType <Debug|Release>] [-Coverage] [-Verbose]
#
# Options:
#   -BuildType: Build configuration (Debug or Release, default: Debug)
#   -Coverage:  Generate code coverage reports (requires gcov/lcov)
#   -Verbose:   Show detailed test output
# =============================================================================

param(
    [ValidateSet("Debug", "Release")]
    [string]$BuildType = "Debug",
    [switch]$Coverage,
    [switch]$Verbose
)

# Color output functions
function Write-Success { param($msg) Write-Host $msg -ForegroundColor Green }
function Write-Error-Custom { param($msg) Write-Host $msg -ForegroundColor Red }
function Write-Info { param($msg) Write-Host $msg -ForegroundColor Cyan }
function Write-Warning-Custom { param($msg) Write-Host $msg -ForegroundColor Yellow }

# Configuration
$PROJECT_ROOT = $PSScriptRoot
$BUILD_DIR = Join-Path $PROJECT_ROOT "build"
$TEST_RESULTS_DIR = Join-Path $PROJECT_ROOT "test_results"
$COVERAGE_DIR = Join-Path $TEST_RESULTS_DIR "coverage"
$TIMESTAMP = Get-Date -Format "yyyy-MM-dd_HH-mm-ss"
$TEST_REPORT = Join-Path $TEST_RESULTS_DIR "test_report_$TIMESTAMP.txt"

# Create results directory
if (-not (Test-Path $TEST_RESULTS_DIR)) {
    New-Item -ItemType Directory -Path $TEST_RESULTS_DIR | Out-Null
}

# Initialize test results
$script:total_tests = 0
$script:passed_tests = 0
$script:failed_tests = 0
$script:failed_test_names = @()

Write-Info "=========================================="
Write-Info "Control Algorithms Library - Test Suite"
Write-Info "=========================================="
Write-Info "Build Type: $BuildType"
Write-Info "Coverage:   $($Coverage.IsPresent)"
Write-Info "Timestamp:  $TIMESTAMP"
Write-Info "=========================================="
Write-Host ""

# Start test report
@"
Control Algorithms Library - Test Report
=========================================
Generated: $(Get-Date -Format "yyyy-MM-dd HH:mm:ss")
Build Type: $BuildType
Coverage Enabled: $($Coverage.IsPresent)

"@ | Out-File -FilePath $TEST_REPORT -Encoding UTF8

# Step 1: Build the project
Write-Info "[1/4] Building project..."
"" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
"Build Phase" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
"===========" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8

# Configure CMake
if (-not (Test-Path $BUILD_DIR)) {
    New-Item -ItemType Directory -Path $BUILD_DIR | Out-Null
}

Push-Location $BUILD_DIR

$cmake_args = @(
    "..",
    "-DCAL_BUILD_TESTS=ON"
)

if ($Coverage) {
    $cmake_args += "-DCMAKE_BUILD_TYPE=Debug"
    $cmake_args += "-DCMAKE_C_FLAGS=--coverage"
    $cmake_args += "-DCMAKE_EXE_LINKER_FLAGS=--coverage"
} else {
    $cmake_args += "-DCMAKE_BUILD_TYPE=$BuildType"
}

Write-Host "  Configuring CMake..."
$cmake_output = & cmake @cmake_args 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Error-Custom "✗ CMake configuration failed!"
    $cmake_output | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    Pop-Location
    exit 1
}

Write-Host "  Building..."
$build_output = & cmake --build . --config $BuildType 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Error-Custom "✗ Build failed!"
    $build_output | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    Pop-Location
    exit 1
}

Write-Success "✓ Build successful"
"Build Status: SUCCESS" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8

Pop-Location

# Step 2: Run all unit tests
Write-Info "`n[2/4] Running unit tests..."
"" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
"Unit Tests" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
"==========" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8

# Find all test executables
$test_executables = @()

# Check common test locations
$test_locations = @(
    (Join-Path $BUILD_DIR "tests\$BuildType"),
    (Join-Path $BUILD_DIR "tests"),
    (Join-Path $BUILD_DIR "$BuildType")
)

foreach ($location in $test_locations) {
    if (Test-Path $location) {
        $found_tests = Get-ChildItem -Path $location -Filter "test_*.exe" -ErrorAction SilentlyContinue
        if ($found_tests) {
            $test_executables += $found_tests
        }
    }
}

if ($test_executables.Count -eq 0) {
    Write-Warning-Custom "⚠ No test executables found!"
    "No test executables found" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
} else {
    Write-Host "  Found $($test_executables.Count) test executable(s)"
    "" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    
    foreach ($test_exe in $test_executables) {
        $test_name = $test_exe.BaseName
        $script:total_tests++
        
        Write-Host "  Running $test_name..." -NoNewline
        
        $test_output = & $test_exe.FullName 2>&1
        $test_exit_code = $LASTEXITCODE
        
        if ($test_exit_code -eq 0) {
            Write-Success " ✓ PASSED"
            $script:passed_tests++
            "[$test_name] PASSED" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
        } else {
            Write-Error-Custom " ✗ FAILED"
            $script:failed_tests++
            $script:failed_test_names += $test_name
            "[$test_name] FAILED (exit code: $test_exit_code)" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
        }
        
        if ($Verbose -or $test_exit_code -ne 0) {
            $test_output | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
            if ($Verbose) {
                $test_output | Write-Host
            }
        }
        
        "" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    }
}

# Step 3: Run property-based tests (if any exist)
Write-Info "`n[3/4] Checking for property-based tests..."
"" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
"Property-Based Tests" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
"=====================" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8

$property_test_dir = Join-Path $PROJECT_ROOT "tests\property"
if (Test-Path $property_test_dir) {
    Write-Host "  Property test directory found"
    "Property test directory exists but no tests implemented yet" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
} else {
    Write-Host "  No property tests found (directory does not exist)"
    "No property-based tests found" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
}

# Step 4: Generate coverage report (if requested)
if ($Coverage) {
    Write-Info "`n[4/4] Generating coverage report..."
    "" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    "Coverage Report" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    "===============" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    
    # Check if gcov is available
    $gcov_available = Get-Command gcov -ErrorAction SilentlyContinue
    $lcov_available = Get-Command lcov -ErrorAction SilentlyContinue
    
    if ($gcov_available) {
        Write-Host "  Collecting coverage data with gcov..."
        
        if (-not (Test-Path $COVERAGE_DIR)) {
            New-Item -ItemType Directory -Path $COVERAGE_DIR | Out-Null
        }
        
        # Find all .gcda files
        $gcda_files = Get-ChildItem -Path $BUILD_DIR -Filter "*.gcda" -Recurse
        
        if ($gcda_files.Count -gt 0) {
            Write-Host "  Found $($gcda_files.Count) coverage data file(s)"
            
            # Run gcov on each file
            foreach ($gcda in $gcda_files) {
                Push-Location $gcda.DirectoryName
                & gcov $gcda.FullName 2>&1 | Out-Null
                Pop-Location
            }
            
            # Try to generate HTML report with lcov if available
            if ($lcov_available) {
                Write-Host "  Generating HTML coverage report with lcov..."
                
                $lcov_info = Join-Path $COVERAGE_DIR "coverage.info"
                & lcov --capture --directory $BUILD_DIR --output-file $lcov_info 2>&1 | Out-Null
                & lcov --remove $lcov_info '*/tests/*' '*/unity/*' --output-file $lcov_info 2>&1 | Out-Null
                & genhtml $lcov_info --output-directory $COVERAGE_DIR 2>&1 | Out-Null
                
                Write-Success "  ✓ Coverage report generated: $COVERAGE_DIR\index.html"
                "Coverage report generated at: $COVERAGE_DIR\index.html" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
            } else {
                Write-Warning-Custom "  ⚠ lcov not found, HTML report not generated"
                "gcov data collected, but lcov not available for HTML report" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
            }
        } else {
            Write-Warning-Custom "  ⚠ No coverage data files found"
            "No coverage data files (.gcda) found" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
        }
    } else {
        Write-Warning-Custom "  ⚠ gcov not found, coverage report not generated"
        Write-Host "  Install gcov/lcov to enable coverage reporting"
        "gcov not available - install MinGW or Cygwin with gcov support" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    }
} else {
    Write-Info "`n[4/4] Skipping coverage report (not requested)"
}

# Generate summary
Write-Info "`n=========================================="
Write-Info "Test Summary"
Write-Info "=========================================="

"" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
"Test Summary" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
"============" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8

$summary = @"
Total Tests:  $script:total_tests
Passed:       $script:passed_tests
Failed:       $script:failed_tests
Success Rate: $(if ($script:total_tests -gt 0) { [math]::Round(($script:passed_tests / $script:total_tests) * 100, 2) } else { 0 })%
"@

Write-Host $summary
$summary | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8

if ($script:failed_tests -gt 0) {
    Write-Error-Custom "`nFailed Tests:"
    "" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    "Failed Tests:" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    foreach ($failed in $script:failed_test_names) {
        Write-Host "  - $failed" -ForegroundColor Red
        "  - $failed" | Out-File -FilePath $TEST_REPORT -Append -Encoding UTF8
    }
}

Write-Info "`n=========================================="
Write-Info "Test report saved to: $TEST_REPORT"
Write-Info "=========================================="

# Exit with appropriate code
if ($script:failed_tests -gt 0) {
    exit 1
} else {
    exit 0
}
