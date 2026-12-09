/* USER CODE BEGIN Header */
/**
  * @file  txul_ed25519.h
  * @brief Ed25519 signature verification (TweetNaCl extract) for the
  *        TX-unlock license — see tx_unlock.c / tools/txul_sign.py.
  */
/* USER CODE END Header */
#ifndef __TXUL_ED25519_H
#define __TXUL_ED25519_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* Largest message accepted by TXUL_Ed25519Verify (stack buffer bound). */
#define TXUL_ED25519_MAX_MSG  64U

/* Standard Ed25519 (RFC 8032, SHA-512) verify of sig over msg[0..len) with
 * public key pk.  Rejects the non-canonical S ≥ L form.  ~50 ms on the H7;
 * `yield` (may be NULL) is called every few hundred µs so the caller can keep
 * the audio pipeline alive (CSDR_ProcessAudioPending — main-loop context). */
bool TXUL_Ed25519Verify(const uint8_t sig[64], const uint8_t *msg, uint32_t len,
                        const uint8_t pk[32], void (*yield)(void));

/* RFC 8032 TEST 1: true if the verifier accepts the reference signature and
 * rejects a one-bit-corrupted copy.  Run before trusting a real verify. */
bool TXUL_Ed25519SelfTest(void (*yield)(void));

#ifdef __cplusplus
}
#endif
#endif /* __TXUL_ED25519_H */
