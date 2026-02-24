#!/bin/bash
# Shell script to generate API documentation using Doxygen
# Control Algorithms Library

echo "=================================="
echo "Control Algorithms Library"
echo "API Documentation Generator"
echo "=================================="
echo ""

# Check if Doxygen is installed
echo "Checking for Doxygen..."
if ! command -v doxygen &> /dev/null; then
    echo "ERROR: Doxygen is not installed or not in PATH"
    echo ""
    echo "Please install Doxygen using one of these methods:"
    echo "  Ubuntu/Debian: sudo apt-get install doxygen"
    echo "  Fedora/RHEL:   sudo dnf install doxygen"
    echo "  macOS:         brew install doxygen"
    echo ""
    exit 1
fi

DOXYGEN_VERSION=$(doxygen --version)
echo "Found Doxygen version: $DOXYGEN_VERSION"
echo ""

# Check if Doxyfile exists
if [ ! -f "Doxyfile" ]; then
    echo "ERROR: Doxyfile not found in current directory"
    echo "Please run this script from the project root directory"
    exit 1
fi

# Clean previous documentation
if [ -d "docs/html" ]; then
    echo "Cleaning previous documentation..."
    rm -rf docs/html
fi

# Generate documentation
echo "Generating API documentation..."
echo ""

START_TIME=$(date +%s)
doxygen Doxyfile
EXIT_CODE=$?

if [ $EXIT_CODE -eq 0 ]; then
    END_TIME=$(date +%s)
    DURATION=$((END_TIME - START_TIME))
    
    echo ""
    echo "=================================="
    echo "Documentation generated successfully!"
    echo "=================================="
    echo ""
    echo "Time taken: $DURATION seconds"
    echo "Output directory: docs/html/"
    echo ""
    
    # Check for warnings
    if [ -f "doxygen_warnings.log" ]; then
        WARNING_COUNT=$(wc -l < doxygen_warnings.log)
        if [ $WARNING_COUNT -gt 0 ]; then
            echo "WARNING: $WARNING_COUNT warning(s) found"
            echo "Check doxygen_warnings.log for details"
            echo ""
        else
            echo "No warnings found!"
            echo ""
        fi
    fi
    
    # Offer to open documentation
    echo "Would you like to open the documentation in your browser? (y/n)"
    read -r response
    if [ "$response" = "y" ] || [ "$response" = "Y" ]; then
        INDEX_PATH="docs/html/index.html"
        if [ -f "$INDEX_PATH" ]; then
            if command -v xdg-open &> /dev/null; then
                xdg-open "$INDEX_PATH"
            elif command -v open &> /dev/null; then
                open "$INDEX_PATH"
            else
                echo "Please open $INDEX_PATH in your browser"
            fi
            echo "Opening documentation..."
        else
            echo "ERROR: index.html not found at $INDEX_PATH"
        fi
    fi
    
else
    echo ""
    echo "=================================="
    echo "ERROR: Documentation generation failed!"
    echo "=================================="
    echo ""
    echo "Check doxygen_warnings.log for error details"
    exit 1
fi
