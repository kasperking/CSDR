//
// LDPC decoder for FT8.
//
// given a 174-bit codeword as an array of log-likelihood of zero,
// return a 174-bit corrected codeword, or zero-length array.
// last 87 bits are the (systematic) plain-text.
// this is an implementation of the sum-product algorithm
// from Sarah Johnson's Iterative Error Correction book.
// codeword[i] = log ( P(x=0) / P(x=1) )
//

#include "ft8_ldpc.h"
#include "ft8_constants.h"

#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <stdbool.h>

static int ldpc_check(uint8_t codeword[]);
static float fast_tanh(float x);
static float fast_atanh(float x);

// ldpc_decode() of ft8_lib (sum-product, 120 kB of stack) is left out.  The
// radio runs bp_decode() one iteration at a time: a full decode takes 5 ms, more
// than the audio loop can spare.

//
// does a 174-bit codeword pass the FT8's LDPC parity checks?
// returns the number of parity errors.
// 0 means total success.
//
static int ldpc_check(uint8_t codeword[])
{
    int errors = 0;

    for (int m = 0; m < FTX_LDPC_M; ++m)
    {
        uint8_t x = 0;
        for (int i = 0; i < kFTX_LDPC_Num_rows[m]; ++i)
        {
            x ^= codeword[kFTX_LDPC_Nm[m][i] - 1];
        }
        if (x != 0)
        {
            ++errors;
        }
    }
    return errors;
}

void bp_decode_begin(bp_state_t* st)
{
    st->iter = 0;
    st->errors = FTX_LDPC_M;

    // initialize message data
    for (int n = 0; n < FTX_LDPC_N; ++n)
    {
        st->tov[n][0] = st->tov[n][1] = st->tov[n][2] = 0;
    }
}

bool bp_decode_step(bp_state_t* st, int max_iters)
{
    const float* codeword = st->log174;
    uint8_t* plain = st->plain;
    float (*tov)[3] = st->tov;
    float (*toc)[7] = st->toc;

    if (st->iter >= max_iters)
    {
        return true;
    }
    ++st->iter;

    // Do a hard decision guess (tov=0 in iter 0)
    int plain_sum = 0;
    for (int n = 0; n < FTX_LDPC_N; ++n)
    {
        plain[n] = ((codeword[n] + tov[n][0] + tov[n][1] + tov[n][2]) > 0) ? 1 : 0;
        plain_sum += plain[n];
    }

    if (plain_sum == 0)
    {
        // message converged to all-zeros, which is prohibited
        return true;
    }

    // Check to see if we have a codeword (check before we do any iter)
    int errors = ldpc_check(plain);

    if (errors < st->errors)
    {
        // we have a better guess - update the result
        st->errors = errors;

        if (errors == 0)
        {
            return true; // Found a perfect answer
        }
    }

    // Send messages from bits to check nodes
    for (int m = 0; m < FTX_LDPC_M; ++m)
    {
        for (int n_idx = 0; n_idx < kFTX_LDPC_Num_rows[m]; ++n_idx)
        {
            int n = kFTX_LDPC_Nm[m][n_idx] - 1;
            // for each (n, m)
            float Tnm = codeword[n];
            for (int m_idx = 0; m_idx < 3; ++m_idx)
            {
                if ((kFTX_LDPC_Mn[n][m_idx] - 1) != m)
                {
                    Tnm += tov[n][m_idx];
                }
            }
            toc[m][n_idx] = fast_tanh(-Tnm / 2);
        }
    }

    // send messages from check nodes to variable nodes
    for (int n = 0; n < FTX_LDPC_N; ++n)
    {
        for (int m_idx = 0; m_idx < 3; ++m_idx)
        {
            int m = kFTX_LDPC_Mn[n][m_idx] - 1;
            // for each (n, m)
            float Tmn = 1.0f;
            for (int n_idx = 0; n_idx < kFTX_LDPC_Num_rows[m]; ++n_idx)
            {
                if ((kFTX_LDPC_Nm[m][n_idx] - 1) != n)
                {
                    Tmn *= toc[m][n_idx];
                }
            }
            tov[n][m_idx] = -2 * fast_atanh(Tmn);
        }
    }

    return st->iter >= max_iters;
}

// Ideas for approximating tanh/atanh:
// * https://varietyofsound.wordpress.com/2011/02/14/efficient-tanh-computation-using-lamberts-continued-fraction/
// * http://functions.wolfram.com/ElementaryFunctions/ArcTanh/10/0001/
// * https://mathr.co.uk/blog/2017-09-06_approximating_hyperbolic_tangent.html
// * https://math.stackexchange.com/a/446411

static float fast_tanh(float x)
{
    if (x < -4.97f)
    {
        return -1.0f;
    }
    if (x > 4.97f)
    {
        return 1.0f;
    }
    float x2 = x * x;
    // float a = x * (135135.0f + x2 * (17325.0f + x2 * (378.0f + x2)));
    // float b = 135135.0f + x2 * (62370.0f + x2 * (3150.0f + x2 * 28.0f));
    // float a = x * (10395.0f + x2 * (1260.0f + x2 * 21.0f));
    // float b = 10395.0f + x2 * (4725.0f + x2 * (210.0f + x2));
    float a = x * (945.0f + x2 * (105.0f + x2));
    float b = 945.0f + x2 * (420.0f + x2 * 15.0f);
    return a / b;
}

static float fast_atanh(float x)
{
    float x2 = x * x;
    // float a = x * (-15015.0f + x2 * (19250.0f + x2 * (-5943.0f + x2 * 256.0f)));
    // float b = (-15015.0f + x2 * (24255.0f + x2 * (-11025.0f + x2 * 1225.0f)));
    // float a = x * (-1155.0f + x2 * (1190.0f + x2 * -231.0f));
    // float b = (-1155.0f + x2 * (1575.0f + x2 * (-525.0f + x2 * 25.0f)));
    float a = x * (945.0f + x2 * (-735.0f + x2 * 64.0f));
    float b = (945.0f + x2 * (-1050.0f + x2 * 225.0f));
    return a / b;
}
