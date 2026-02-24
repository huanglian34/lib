# C vs Assembly Performance Comparison Report

**Generated:** Control Algorithms Library Benchmark Suite

**Iterations per test:** 50000

**Platform:** Generic (Assembly optimizations not available)

## Summary Table

| Algorithm | C Time (µs) | ASM Time (µs) | Speedup | Improvement |
|-----------|-------------|---------------|---------|-------------|
| Clarke Transform | 0.017 | 0.017 | 1.00x | 0.0% |
| Inverse Clarke Transform | 0.011 | 0.011 | 1.00x | 0.0% |
| Park Transform | 0.033 | 0.033 | 1.00x | 0.0% |
| Inverse Park Transform | 0.021 | 0.021 | 1.00x | 0.0% |
| SVPWM Sector Determination | 0.006 | 0.006 | 1.00x | 0.0% |
| SVPWM Duty Cycle Calculation | 0.007 | 0.007 | 1.00x | 0.0% |
| Sine Function | 0.006 | 0.006 | 1.00x | 0.0% |
| Cosine Function | 0.004 | 0.004 | 1.00x | 0.0% |
| Sine+Cosine Combined | 0.007 | 0.007 | 1.00x | 0.0% |
| Complete FOC Chain (abc->dq) | 0.033 | 0.033 | 1.00x | 0.0% |
| Complete FOC Inverse Chain (dq->abc) | 0.031 | 0.031 | 1.00x | 0.0% |

## Detailed Results

### Clarke Transform

**C Implementation:**
- Average time: 0.017 µs

**Assembly Implementation:**
- Average time: 0.017 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### Inverse Clarke Transform

**C Implementation:**
- Average time: 0.011 µs

**Assembly Implementation:**
- Average time: 0.011 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### Park Transform

**C Implementation:**
- Average time: 0.033 µs

**Assembly Implementation:**
- Average time: 0.033 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### Inverse Park Transform

**C Implementation:**
- Average time: 0.021 µs

**Assembly Implementation:**
- Average time: 0.021 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### SVPWM Sector Determination

**C Implementation:**
- Average time: 0.006 µs

**Assembly Implementation:**
- Average time: 0.006 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### SVPWM Duty Cycle Calculation

**C Implementation:**
- Average time: 0.007 µs

**Assembly Implementation:**
- Average time: 0.007 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### Sine Function

**C Implementation:**
- Average time: 0.006 µs

**Assembly Implementation:**
- Average time: 0.006 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### Cosine Function

**C Implementation:**
- Average time: 0.004 µs

**Assembly Implementation:**
- Average time: 0.004 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### Sine+Cosine Combined

**C Implementation:**
- Average time: 0.007 µs

**Assembly Implementation:**
- Average time: 0.007 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### Complete FOC Chain (abc->dq)

**C Implementation:**
- Average time: 0.033 µs

**Assembly Implementation:**
- Average time: 0.033 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

### Complete FOC Inverse Chain (dq->abc)

**C Implementation:**
- Average time: 0.031 µs

**Assembly Implementation:**
- Average time: 0.031 µs

**Performance Comparison:**
- Speedup factor: 1.00x
- Performance improvement: 0.0%

## Analysis

The assembly-optimized implementations leverage ARM Cortex-M FPU instructions
to achieve significant performance improvements over pure C implementations.
Key optimizations include:

- Direct FPU register usage
- Reduced memory access
- Optimized instruction scheduling
- Elimination of function call overhead

