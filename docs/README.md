# Control Algorithms Library - API Documentation

## Overview

This directory contains the API documentation for the Control Algorithms Library. The documentation is generated from Doxygen comments in the header files.

## Documentation Structure

The API documentation covers:

- **Core Types and Definitions** (`cal_types.h`, `cal_error.h`, `cal_config.h`)
- **FOC Transforms** (Clarke, Park, SVPWM)
- **Control Algorithms** (PID variants, advanced control, nonlinear control)
- **Motor Control** (Current loop, speed loop, position loop, FOC chain)
- **Power Control** (Buck, Boost, Buck-Boost, LLC, soft start, protection)
- **Filters** (Low-pass, moving average, Kalman, IIR, FIR, median, Butterworth)
- **Observers** (Sliding mode, EKF, Luenberger)
- **Sensorless Control** (I/F startup, HFI, hybrid sensorless)
- **Weakening Control** (Voltage limit weakening, MTPA)
- **Parameter Identification** (Resistance, inductance, RLS)
- **Mathematical Functions** (Trigonometry, CORDIC, lookup tables)
- **Matrix Operations** (Add, multiply, transpose, inverse, decomposition)
- **Signal Processing** (FFT, IFFT, window functions)
- **Interpolation** (Linear, cubic spline, least squares)
- **Optimization** (Gradient descent, Newton method, particle swarm)
- **PWM Modulation** (SVPWM, SPWM, DPWM, deadtime compensation)
- **Advanced Algorithms** (Fuzzy PID, sliding mode, MPC, neural PID, genetic algorithm)

## Generating Documentation

### Prerequisites

You need to install Doxygen to generate the HTML documentation:

#### Windows

**Option 1: Using Chocolatey**
```powershell
choco install doxygen.install
```

**Option 2: Using winget**
```powershell
winget install DimitriVanHeesch.Doxygen
```

**Option 3: Manual Installation**
1. Download Doxygen from https://www.doxygen.nl/download.html
2. Run the installer
3. Add Doxygen to your PATH

#### Linux (Ubuntu/Debian)
```bash
sudo apt-get install doxygen
```

#### Linux (Fedora/RHEL)
```bash
sudo dnf install doxygen
```

#### macOS
```bash
brew install doxygen
```

### Generating HTML Documentation

Once Doxygen is installed, generate the documentation:

#### Windows (PowerShell)
```powershell
# From the project root directory
doxygen Doxyfile
```

#### Linux/macOS
```bash
# From the project root directory
doxygen Doxyfile
```

Or use the provided script:

#### Windows
```powershell
.\generate_docs.ps1
```

#### Linux/macOS
```bash
./generate_docs.sh
```

### Viewing Documentation

After generation, open the documentation in your browser:

#### Windows
```powershell
start docs/html/index.html
```

#### Linux
```bash
xdg-open docs/html/index.html
```

#### macOS
```bash
open docs/html/index.html
```

## Documentation Features

The generated documentation includes:

- **Module Organization**: Algorithms grouped by category
- **Function Documentation**: Detailed description of each function
- **Parameter Documentation**: Description of all parameters
- **Return Values**: Error codes and return value descriptions
- **Usage Examples**: Code examples where applicable
- **Mathematical Formulas**: Algorithm equations and principles
- **Cross-References**: Links between related functions and types
- **Source Code Browser**: Browse the source code with syntax highlighting
- **Search Functionality**: Full-text search across all documentation
- **Call Graphs**: Function call relationships (if Graphviz is installed)
- **File Dependencies**: Include file relationships

## Documentation Standards

All public APIs follow these documentation standards:

1. **File Header**: Brief description of the module
2. **Function Documentation**:
   - Brief description
   - Detailed description (if needed)
   - Parameter descriptions with `@param`
   - Return value description with `@return`
   - Notes and warnings with `@note` and `@warning`
   - Requirements traceability
3. **Structure Documentation**: Description of each field
4. **Enumeration Documentation**: Description of each value
5. **Mathematical Formulas**: Equations in comments

## Doxygen Configuration

The documentation is configured in `Doxyfile` with the following settings:

- **Input**: `include/`, `src/`, `README.md`
- **Output**: `docs/html/`
- **Language**: English (with UTF-8 support for Chinese comments)
- **Optimization**: Optimized for C language
- **Features**:
  - Source code browser enabled
  - Tree view navigation
  - Search engine enabled
  - Warnings logged to `doxygen_warnings.log`
  - Macro expansion enabled
  - Recursive directory scanning

## Troubleshooting

### Doxygen Not Found

If you get "command not found" error:
1. Verify Doxygen is installed: `doxygen --version`
2. Check if Doxygen is in your PATH
3. Restart your terminal after installation

### Missing Documentation

If some functions are not documented:
1. Check `doxygen_warnings.log` for warnings
2. Ensure header files have proper Doxygen comments
3. Verify the file is included in the INPUT path

### Encoding Issues

If you see garbled Chinese characters:
1. Ensure your editor saves files as UTF-8
2. Check the `INPUT_ENCODING = UTF-8` setting in Doxyfile
3. Verify `ALLOW_UNICODE_NAMES = YES` is set

## Contributing Documentation

When adding new algorithms or modifying existing ones:

1. **Add Doxygen Comments**: Use `/** */` style comments
2. **Document All Parameters**: Use `@param[in]`, `@param[out]`, `@param[in,out]`
3. **Document Return Values**: Use `@return` with error codes
4. **Add Examples**: Include usage examples where helpful
5. **Link Requirements**: Reference requirement numbers
6. **Regenerate Docs**: Run `doxygen Doxyfile` to verify

## Documentation Quality Checks

Before committing changes:

1. **No Warnings**: Check `doxygen_warnings.log` is empty or minimal
2. **Complete Coverage**: All public functions are documented
3. **Accurate Descriptions**: Documentation matches implementation
4. **Valid Links**: Cross-references work correctly
5. **Readable Output**: Generated HTML is properly formatted

## Additional Resources

- **Doxygen Manual**: https://www.doxygen.nl/manual/
- **Doxygen Commands**: https://www.doxygen.nl/manual/commands.html
- **Markdown Support**: https://www.doxygen.nl/manual/markdown.html

## License

The documentation is part of the Control Algorithms Library and follows the same license as the source code.
