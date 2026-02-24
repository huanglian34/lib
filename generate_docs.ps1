# PowerShell script to generate API documentation using Doxygen
# Control Algorithms Library

Write-Host "==================================" -ForegroundColor Cyan
Write-Host "Control Algorithms Library" -ForegroundColor Cyan
Write-Host "API Documentation Generator" -ForegroundColor Cyan
Write-Host "==================================" -ForegroundColor Cyan
Write-Host ""

# Check if Doxygen is installed
Write-Host "Checking for Doxygen..." -ForegroundColor Yellow
$doxygenPath = Get-Command doxygen -ErrorAction SilentlyContinue

if (-not $doxygenPath) {
    Write-Host "ERROR: Doxygen is not installed or not in PATH" -ForegroundColor Red
    Write-Host ""
    Write-Host "Please install Doxygen using one of these methods:" -ForegroundColor Yellow
    Write-Host "  1. Chocolatey: choco install doxygen.install" -ForegroundColor White
    Write-Host "  2. winget: winget install DimitriVanHeesch.Doxygen" -ForegroundColor White
    Write-Host "  3. Manual: Download from https://www.doxygen.nl/download.html" -ForegroundColor White
    Write-Host ""
    exit 1
}

$doxygenVersion = & doxygen --version
Write-Host "Found Doxygen version: $doxygenVersion" -ForegroundColor Green
Write-Host ""

# Check if Doxyfile exists
if (-not (Test-Path "Doxyfile")) {
    Write-Host "ERROR: Doxyfile not found in current directory" -ForegroundColor Red
    Write-Host "Please run this script from the project root directory" -ForegroundColor Yellow
    exit 1
}

# Clean previous documentation
if (Test-Path "docs/html") {
    Write-Host "Cleaning previous documentation..." -ForegroundColor Yellow
    Remove-Item -Path "docs/html" -Recurse -Force
}

# Generate documentation
Write-Host "Generating API documentation..." -ForegroundColor Yellow
Write-Host ""

$startTime = Get-Date
& doxygen Doxyfile

if ($LASTEXITCODE -eq 0) {
    $endTime = Get-Date
    $duration = $endTime - $startTime
    
    Write-Host ""
    Write-Host "==================================" -ForegroundColor Green
    Write-Host "Documentation generated successfully!" -ForegroundColor Green
    Write-Host "==================================" -ForegroundColor Green
    Write-Host ""
    Write-Host "Time taken: $($duration.TotalSeconds) seconds" -ForegroundColor Cyan
    Write-Host "Output directory: docs/html/" -ForegroundColor Cyan
    Write-Host ""
    
    # Check for warnings
    if (Test-Path "doxygen_warnings.log") {
        $warningCount = (Get-Content "doxygen_warnings.log" | Measure-Object -Line).Lines
        if ($warningCount -gt 0) {
            Write-Host "WARNING: $warningCount warning(s) found" -ForegroundColor Yellow
            Write-Host "Check doxygen_warnings.log for details" -ForegroundColor Yellow
            Write-Host ""
        } else {
            Write-Host "No warnings found!" -ForegroundColor Green
            Write-Host ""
        }
    }
    
    # Offer to open documentation
    Write-Host "Would you like to open the documentation in your browser? (Y/N)" -ForegroundColor Cyan
    $response = Read-Host
    if ($response -eq "Y" -or $response -eq "y") {
        $indexPath = Join-Path (Get-Location) "docs\html\index.html"
        if (Test-Path $indexPath) {
            Start-Process $indexPath
            Write-Host "Opening documentation..." -ForegroundColor Green
        } else {
            Write-Host "ERROR: index.html not found at $indexPath" -ForegroundColor Red
        }
    }
    
} else {
    Write-Host ""
    Write-Host "==================================" -ForegroundColor Red
    Write-Host "ERROR: Documentation generation failed!" -ForegroundColor Red
    Write-Host "==================================" -ForegroundColor Red
    Write-Host ""
    Write-Host "Check doxygen_warnings.log for error details" -ForegroundColor Yellow
    exit 1
}
