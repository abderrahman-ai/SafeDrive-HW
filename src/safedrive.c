/*
 * ============================================================================
 * Fichier     : safedrive.c
 * Projet      : SafeDrive-HW — Superviseur Materiel Fail-Safe & Firmware C
 * Standard    : ISO C99 (100% Langage C pur)
 *
 * Description :
 *   1. Machine a etats finis (FSM) et diagnostic croise du microcontroleur.
 *   2. Modele comportemental exact (au bit et au front d'horloge pres) des
 *      equations de Karnaugh et des bascules D / RS de SafeDrive_HW.circ.
 * ============================================================================
 */

#include "safedrive.h"

/* -------------------------------------------------------------------------- */
/* 1. Fonctions de la Machine a Etats Finis (FSM) du Microcontroleur          */
/* -------------------------------------------------------------------------- */

DriveState_t safedrive_fsm_next_mode(DriveState_t current)
{
    if (current == STATE_IDLE) {
        return STATE_DRIVE_FWD;
    }
    if (current == STATE_DRIVE_FWD) {
        return STATE_DRIVE_REV;
    }
    return STATE_IDLE;
}

void safedrive_fsm_commands(DriveState_t state, uint8_t *cmd_fwd, uint8_t *cmd_rev)
{
    switch (state) {
        case STATE_DRIVE_FWD:
            *cmd_fwd = 1U;
            *cmd_rev = 0U;
            break;

        case STATE_DRIVE_REV:
            *cmd_fwd = 0U;
            *cmd_rev = 1U;
            break;

        case STATE_FAULT_SHORT_TEST:
            /* Injection volontaire d'une commande de court-circuit (1, 1) */
            *cmd_fwd = 1U;
            *cmd_rev = 1U;
            break;

        case STATE_IDLE:
        default:
            *cmd_fwd = 0U;
            *cmd_rev = 0U;
            break;
    }
}

const char *safedrive_state_name(DriveState_t state)
{
    switch (state) {
        case STATE_IDLE:             return "IDLE (0,0)";
        case STATE_DRIVE_FWD:        return "DRIVE_FWD (1,0)";
        case STATE_DRIVE_REV:        return "DRIVE_REV (0,1)";
        case STATE_FAULT_SHORT_TEST: return "BUG_SHORT_CIRCUIT (1,1)";
        default:                     return "UNKNOWN";
    }
}

/* Retourne 0 si unanimite, ou l'indice (1, 2, 3) du capteur discordant */
int8_t safedrive_identify_faulty_sensor(uint8_t s1, uint8_t s2, uint8_t s3)
{
    if ((s1 == s2) && (s2 == s3)) {
        return 0;
    }
    if (s2 == s3) {
        return 1; /* S1 contredit S2 et S3 */
    }
    if (s1 == s3) {
        return 2; /* S2 contredit S1 et S3 */
    }
    return 3;     /* S3 contredit S1 et S2 */
}

/* -------------------------------------------------------------------------- */
/* 2. Modele Numerique Exact des 3 Blocs Materiels (SafeDrive_HW.circ)        */
/* -------------------------------------------------------------------------- */

void safedrive_hw_init(SafeDriveSeqState_t *seq)
{
    seq->q1       = 0U;
    seq->q0       = 0U;
    seq->prev_clk = 0U;
    seq->rs_latch = 0U;
}

void safedrive_hw_step(SafeDriveSeqState_t *seq,
                       const SafeDriveInputs_t *in,
                       SafeDriveOutputs_t *out)
{
    uint8_t s1 = in->s1 & 1U;
    uint8_t s2 = in->s2 & 1U;
    uint8_t s3 = in->s3 & 1U;
    uint8_t f  = in->cmd_fwd & 1U;
    uint8_t r  = in->cmd_rev & 1U;
    uint8_t clk = in->wdt_clk & 1U;
    uint8_t hb  = in->heartbeat_mcu & 1U;
    uint8_t rst = in->manual_reset & 1U;

    /* --- BLOC 1 : Voteur Majoritaire TMR (2-sur-3) & Diagnostic XOR --- */
    /* O = S1.S2 + S2.S3 + S1.S3 */
    uint8_t obs = (uint8_t)((s1 & s2) | (s2 & s3) | (s1 & s3));
    /* E_cap = (S1 ^ S2) + (S2 ^ S3) */
    uint8_t sf  = (uint8_t)((s1 ^ s2) | (s2 ^ s3));

    /* --- BLOC 2 : Compteur Synchrone 2 bits (Bascules D) + Verrou RS --- */
    uint8_t dff_reset = (uint8_t)(hb | rst);
    if (dff_reset != 0U) {
        /* Remise a zero asynchrone prioritaire des deux bascules D */
        seq->q0 = 0U;
        seq->q1 = 0U;
    } else if ((seq->prev_clk == 0U) && (clk == 1U)) {
        /* Front montant de WDT_CLK : D0 = ~Q0, D1 = Q1 ^ Q0 */
        uint8_t next_q0 = (uint8_t)(seq->q0 ^ 1U);
        uint8_t next_q1 = (uint8_t)(seq->q1 ^ seq->q0);
        seq->q0 = next_q0;
        seq->q1 = next_q1;
    }
    seq->prev_clk = clk;

    /* Detection TIMEOUT = Q1 . Q0 et mise a jour de la bascule RS */
    uint8_t timeout = (uint8_t)(seq->q1 & seq->q0);
    if (rst != 0U) {
        seq->rs_latch = 0U;
    } else if (timeout != 0U) {
        seq->rs_latch = 1U;
    }
    uint8_t w = seq->rs_latch;

    /* --- BLOC 3 : Interlock Pont en H (Tableaux de Karnaugh 4 variables) --- */
    /* M_FWD = F . ~R . ~O . ~W */
    uint8_t mfwd = (uint8_t)(f & (r ^ 1U) & (obs ^ 1U) & (w ^ 1U));
    /* M_REV = ~F . R . ~W  (O elimine : recul de degagement autorise) */
    uint8_t mrev = (uint8_t)((f ^ 1U) & r & (w ^ 1U));
    /* A_sys = (F . R) + W + E_cap */
    uint8_t alarm = (uint8_t)((f & r) | w | sf);

    /* Affectation des sorties */
    out->obs_valid    = obs;
    out->sensor_fault = sf;
    out->cnt_q1       = seq->q1;
    out->cnt_q0       = seq->q0;
    out->wdt_fault    = w;
    out->mosfet_fwd   = mfwd;
    out->mosfet_rev   = mrev;
    out->sys_alarm    = alarm;
}
