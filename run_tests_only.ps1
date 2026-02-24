#!/usr/bin/env pwsh
# =============================================================================
# Quick Test Runner - Runs tests without rebuilding
# =============================================================================
# This script runs existing test executables without rebuilding the project.
# Use this for quick test runs after the project has already been built.
#
# Usage:
#   .\run_tests_only.ps1 [-Verbose]
# =============================================================================

param(
    [switch]$Verbose
)

# Color output functions
function Write-Success { param($msg) Write-Host $msg -ForegroundColor Green }
function Write-Error-Custom { param($msg) Write-Host $msg -ForegroundColor Red }
function Write-Info { param($msg) Write-Host $msg -ForegroundColor Cyan }

$PROJECT_ROOT = $PSScriptRoot
$BUILD_DIR = Join-Path $PROJECT_ROOT "build"

if (-not (Test-Path $BUILD_DIR)) {
    Write-Error-Custom "Build directory not found. Please run .\run_all_tests.ps1 first to build the project."
    exit 1
}

Write-Info "Running tests with CTest..."
Write-Host ""

Push-Location $BUILD_DIR

if ($Verbose) {
    & ctest --output-on-failure -C Debug --verbose
} else {
    & ctest --output-on-failure -C Debug
}

$exit_code = $LASTEXITCODE

Pop-Location

if ($exit_code -eq 0) {
    Write-Success "`n✓ All tests passed!"
} else {
    Write-Error-Custom "`n✗ Some tests failed. See output above for details."
}

exit $exit_code
