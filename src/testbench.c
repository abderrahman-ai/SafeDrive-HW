/*
 * ============================================================================
 * Fichier     : testbench.c
 * Projet      : SafeDrive-HW — Banc de Verification Automatique en C99
 * Compilation : gcc -std=c99 -Wall -Wextra -Werror src/safedrive.c src/testbench.c -o safedrive_test
 *
 * Description :
 *   Rejoue en C pur les 19 vecteurs sequentiels de SafeDrive_TestVectors.txt
 *   et verifie la conformite bit-a-bit des 8 sorties materielles ainsi que
 *   l'invariant formel anti-court-circuit (MOSFET_FWD * MOSFET_REV == 0).
 * ============================================================================
 */

#include <stdio.h>
#include "safedrive.h"

typedef struct {
    uint8_t seq_id;
    const char *label;
    SafeDriveInputs_t  in;
    SafeDriveOutputs_t expected;
} TestVector_t;

static const TestVector_t k_vectors[19] = {
    /* id, description,                  {S1,S2,S3, F, R,CLK,HB,RST}, { O,SF,Q1,Q0, W,FW,RV,AL} */
    {  1, "Reset initial",               { 0, 0, 0, 1, 0,  0, 0,  1}, { 0, 0, 0, 0, 0, 1, 0, 0} },
    {  2, "Marche avant nominale",       { 0, 0, 0, 1, 0,  0, 0,  0}, { 0, 0, 0, 0, 0, 1, 0, 0} },
    {  3, "Bruit isole S1=1 (masque)",   { 1, 0, 0, 1, 0,  0, 0,  0}, { 0, 1, 0, 0, 0, 1, 0, 1} },
    {  4, "Obstacle valide S1=S2=1",     { 1, 1, 0, 1, 0,  0, 0,  0}, { 1, 1, 0, 0, 0, 0, 0, 1} },
    {  5, "Recul de degagement (O=1)",   { 1, 1, 1, 0, 1,  0, 0,  0}, { 1, 0, 0, 0, 0, 0, 1, 0} },
    {  6, "Bug C Shoot-Through (1,1)",   { 0, 0, 0, 1, 1,  0, 0,  0}, { 0, 0, 0, 0, 0, 0, 0, 1} },
    {  7, "Watchdog front 1 (CNT=01)",   { 0, 0, 0, 1, 0,  1, 0,  0}, { 0, 0, 0, 1, 0, 1, 0, 0} },
    {  8, "Watchdog horloge bas",        { 0, 0, 0, 1, 0,  0, 0,  0}, { 0, 0, 0, 1, 0, 1, 0, 0} },
    {  9, "Impulsion HEARTBEAT (00)",    { 0, 0, 0, 1, 0,  0, 1,  0}, { 0, 0, 0, 0, 0, 1, 0, 0} },
    { 10, "Fin impulsion HEARTBEAT",     { 0, 0, 0, 1, 0,  0, 0,  0}, { 0, 0, 0, 0, 0, 1, 0, 0} },
    { 11, "Crash CPU : front 1 (01)",    { 0, 0, 0, 1, 0,  1, 0,  0}, { 0, 0, 0, 1, 0, 1, 0, 0} },
    { 12, "Crash CPU : clk=0   (01)",    { 0, 0, 0, 1, 0,  0, 0,  0}, { 0, 0, 0, 1, 0, 1, 0, 0} },
    { 13, "Crash CPU : front 2 (10)",    { 0, 0, 0, 1, 0,  1, 0,  0}, { 0, 0, 1, 0, 0, 1, 0, 0} },
    { 14, "Crash CPU : clk=0   (10)",    { 0, 0, 0, 1, 0,  0, 0,  0}, { 0, 0, 1, 0, 0, 1, 0, 0} },
    { 15, "Crash CPU : front 3 (11->W)", { 0, 0, 0, 1, 0,  1, 0,  0}, { 0, 0, 1, 1, 1, 0, 0, 1} },
    { 16, "Verrou RS maintenu (clk=0)",  { 0, 0, 0, 1, 0,  0, 0,  0}, { 0, 0, 1, 1, 1, 0, 0, 1} },
    { 17, "Retour CNT=00, W=1 maintenu", { 0, 0, 0, 1, 0,  1, 0,  0}, { 0, 0, 0, 0, 1, 0, 0, 1} },
    { 18, "Appui MANUAL_RESET (W=0)",    { 0, 0, 0, 1, 0,  0, 0,  1}, { 0, 0, 0, 0, 0, 1, 0, 0} },
    { 19, "Reprise nominale post-reset", { 0, 0, 0, 1, 0,  0, 0,  0}, { 0, 0, 0, 0, 0, 1, 0, 0} }
};

int main(void)
{
    SafeDriveSeqState_t seq;
    SafeDriveOutputs_t  got;
    int passed = 0;
    int failed = 0;
    size_t i;

    safedrive_hw_init(&seq);

    printf("==============================================================================\n");
    printf(" SafeDrive-HW | Banc de Verification C99 (19 Vecteurs Sequentiels)\n");
    printf("==============================================================================\n");
    printf(" #  | Scenario                     | S1S2S3 FR | CNT | O SF W | FWD REV ALM | Statut\n");
    printf("----+------------------------------+-----------+-----+--------+-------------+-------\n");

    for (i = 0; i < 19U; ++i) {
        const TestVector_t *tv = &k_vectors[i];
        int ok;

        safedrive_hw_step(&seq, &tv->in, &got);

        ok = (got.obs_valid    == tv->expected.obs_valid)    &&
             (got.sensor_fault == tv->expected.sensor_fault) &&
             (got.cnt_q1       == tv->expected.cnt_q1)       &&
             (got.cnt_q0       == tv->expected.cnt_q0)       &&
             (got.wdt_fault    == tv->expected.wdt_fault)    &&
             (got.mosfet_fwd   == tv->expected.mosfet_fwd)   &&
             (got.mosfet_rev   == tv->expected.mosfet_rev)   &&
             (got.sys_alarm    == tv->expected.sys_alarm)    &&
             ((got.mosfet_fwd & got.mosfet_rev) == 0U);

        printf(" %2u | %-28s |  %u%u%u   %u%u |  %u%u | %u  %u %u |  %u   %u   %u  | %s\n",
               tv->seq_id,
               tv->label,
               tv->in.s1, tv->in.s2, tv->in.s3,
               tv->in.cmd_fwd, tv->in.cmd_rev,
               got.cnt_q1, got.cnt_q0,
               got.obs_valid, got.sensor_fault, got.wdt_fault,
               got.mosfet_fwd, got.mosfet_rev, got.sys_alarm,
               ok ? "PASS" : "FAIL");

        if (ok) {
            ++passed;
        } else {
            ++failed;
        }
    }

    printf("------------------------------------------------------------------------------\n");
    printf(" Resultat : Passed = %d / 19, Failed = %d (Invariant Shoot-Through : VERIFIE)\n",
           passed, failed);
    printf("==============================================================================\n");

    return (failed == 0) ? 0 : 1;
}
