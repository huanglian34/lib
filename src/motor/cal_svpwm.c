/**
 * @file cal_svpwm.c
 * @brief Space Vector PWM (SVPWM) modulation algorithm implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_svpwm.h"
#include "cal_math.h"
#include <math.h>

cal_error_t cal_svpwm_get_sector(const cal_alphabeta_t* alphabeta, uint8_t* sector)
{
    if (alphabeta == NULL || sector == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    cal_real_t valpha = alphabeta->alpha;
    cal_real_t vbeta = alphabeta->beta;

    cal_real_t u_ref1 = vbeta;
    cal_real_t u_ref2 = (cal_real_t)(-CAL_SQRT3_2) * valpha - (cal_real_t)(0.5) * vbeta;
    cal_real_t u_ref3 = (cal_real_t)(CAL_SQRT3_2) * valpha - (cal_real_t)(0.5) * vbeta;

    uint8_t n = 0;
    if (u_ref1 > (cal_real_t)(0.0)) n += 4;
    if (u_ref2 > (cal_real_t)(0.0)) n += 2;
    if (u_ref3 > (cal_real_t)(0.0)) n += 1;

    static const uint8_t sector_map[8] = {
        0, 2, 6, 1, 4, 3, 5, 0
    };

    *sector = sector_map[n];

    if (*sector < 1 || *sector > 6) {
        return CAL_ERROR_INVALID_PARAM;
    }

    return CAL_OK;
}

cal_error_t cal_svpwm_calc_times(const cal_alphabeta_t* alphabeta,
                                  cal_real_t vdc,
                                  cal_real_t ts,
                                  uint8_t sector,
                                  cal_real_t* t1,
                                  cal_real_t* t2,
                                  cal_real_t* t0)
{
    if (alphabeta == NULL || t1 == NULL || t2 == NULL || t0 == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    if (sector < 1 || sector > 6) {
        return CAL_ERROR_INVALID_PARAM;
    }

    if (vdc <= CAL_EPSILON) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }

    if (ts <= (cal_real_t)(0.0)) {
        return CAL_ERROR_INVALID_PARAM;
    }

    cal_real_t valpha = alphabeta->alpha;
    cal_real_t vbeta = alphabeta->beta;

    cal_real_t k = ts / vdc;

    cal_real_t x, y, z;

    switch (sector) {
        case 1:
            x = (cal_real_t)(CAL_SQRT3) * k * vbeta;
            y = k * ((cal_real_t)(CAL_SQRT3) * valpha - vbeta);
            z = ts - x - y;
            *t1 = x;
            *t2 = y;
            *t0 = z;
            break;

        case 2:
            x = k * ((cal_real_t)(CAL_SQRT3) * valpha + vbeta);
            y = (cal_real_t)(-CAL_SQRT3) * k * vbeta;
            z = ts - x - y;
            *t1 = x;
            *t2 = y;
            *t0 = z;
            break;

        case 3:
            x = k * (vbeta - (cal_real_t)(CAL_SQRT3) * valpha);
            y = k * ((cal_real_t)(CAL_SQRT3) * valpha + vbeta);
            z = ts - x - y;
            *t1 = x;
            *t2 = y;
            *t0 = z;
            break;

        case 4:
            x = (cal_real_t)(-CAL_SQRT3) * k * vbeta;
            y = k * ((cal_real_t)(-CAL_SQRT3) * valpha + vbeta);
            z = ts - x - y;
            *t1 = x;
            *t2 = y;
            *t0 = z;
            break;

        case 5:
            x = k * ((cal_real_t)(-CAL_SQRT3) * valpha - vbeta);
            y = (cal_real_t)(CAL_SQRT3) * k * vbeta;
            z = ts - x - y;
            *t1 = x;
            *t2 = y;
            *t0 = z;
            break;

        case 6:
            x = k * (-vbeta + (cal_real_t)(CAL_SQRT3) * valpha);
            y = k * ((cal_real_t)(-CAL_SQRT3) * valpha - vbeta);
            z = ts - x - y;
            *t1 = x;
            *t2 = y;
            *t0 = z;
            break;

        default:
            return CAL_ERROR_INVALID_PARAM;
    }

    return CAL_OK;
}

cal_error_t cal_svpwm_calc_duty(uint8_t sector,
                                 cal_real_t t1,
                                 cal_real_t t2,
                                 cal_real_t t0,
                                 cal_abc_t* duty)
{
    if (duty == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    if (sector < 1 || sector > 6) {
        return CAL_ERROR_INVALID_PARAM;
    }

    cal_real_t ts = t1 + t2 + t0;

    if (ts <= CAL_EPSILON) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }

    cal_real_t ta, tb, tc;
    cal_real_t t0_half = t0 * (cal_real_t)(0.5);

    switch (sector) {
        case 1:
            ta = t0_half + t1 + t2;
            tb = t0_half + t2;
            tc = t0_half;
            break;

        case 2:
            ta = t0_half + t1;
            tb = t0_half + t1 + t2;
            tc = t0_half;
            break;

        case 3:
            ta = t0_half;
            tb = t0_half + t1 + t2;
            tc = t0_half + t2;
            break;

        case 4:
            ta = t0_half;
            tb = t0_half + t1;
            tc = t0_half + t1 + t2;
            break;

        case 5:
            ta = t0_half + t2;
            tb = t0_half;
            tc = t0_half + t1 + t2;
            break;

        case 6:
            ta = t0_half + t1 + t2;
            tb = t0_half;
            tc = t0_half + t1;
            break;

        default:
            return CAL_ERROR_INVALID_PARAM;
    }

    duty->a = ta / ts;
    duty->b = tb / ts;
    duty->c = tc / ts;

    return CAL_OK;
}

cal_error_t cal_svpwm_modulate(const cal_alphabeta_t* alphabeta,
                                const cal_svpwm_config_t* config,
                                cal_svpwm_output_t* output)
{
    cal_error_t err;

    if (alphabeta == NULL || config == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    if (config->vdc <= CAL_EPSILON) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }

    if (config->ts <= (cal_real_t)(0.0)) {
        return CAL_ERROR_INVALID_PARAM;
    }

    cal_real_t v_mag = cal_sqrt(alphabeta->alpha * alphabeta->alpha + 
                                 alphabeta->beta * alphabeta->beta);

    cal_real_t v_max = config->vdc / (cal_real_t)(CAL_SQRT3);

    cal_alphabeta_t v_limited = *alphabeta;
    
    if (v_mag > v_max) {
        if (config->overmodulation == (cal_real_t)(0.0)) {
            return CAL_ERROR_OUT_OF_RANGE;
        } else {
            cal_real_t scale = v_max / v_mag;
            v_limited.alpha = alphabeta->alpha * scale;
            v_limited.beta = alphabeta->beta * scale;
        }
    }

    err = cal_svpwm_get_sector(&v_limited, &output->sector);
    if (err != CAL_OK) {
        return err;
    }

    err = cal_svpwm_calc_times(&v_limited,
                               config->vdc,
                               config->ts,
                               output->sector,
                               &output->t1,
                               &output->t2,
                               &output->t0);
    if (err != CAL_OK) {
        return err;
    }

    if (output->t1 < (cal_real_t)(0.0) || output->t2 < (cal_real_t)(0.0) || output->t0 < (cal_real_t)(0.0)) {
        cal_real_t t_sum = output->t1 + output->t2 + output->t0;
        
        if (t_sum > config->ts) {
            cal_real_t scale = config->ts / t_sum;
            output->t1 *= scale;
            output->t2 *= scale;
            output->t0 = config->ts - output->t1 - output->t2;
        } else {
            if (output->t1 < (cal_real_t)(0.0)) output->t1 = (cal_real_t)(0.0);
            if (output->t2 < (cal_real_t)(0.0)) output->t2 = (cal_real_t)(0.0);
            if (output->t0 < (cal_real_t)(0.0)) output->t0 = (cal_real_t)(0.0);
            
            output->t0 = config->ts - output->t1 - output->t2;
            if (output->t0 < (cal_real_t)(0.0)) output->t0 = (cal_real_t)(0.0);
        }
    }

    err = cal_svpwm_calc_duty(output->sector,
                              output->t1,
                              output->t2,
                              output->t0,
                              &output->duty);
    if (err != CAL_OK) {
        return err;
    }

    output->duty.a = cal_saturate(output->duty.a, (cal_real_t)(0.0), (cal_real_t)(1.0));
    output->duty.b = cal_saturate(output->duty.b, (cal_real_t)(0.0), (cal_real_t)(1.0));
    output->duty.c = cal_saturate(output->duty.c, (cal_real_t)(0.0), (cal_real_t)(1.0));

    return CAL_OK;
}
