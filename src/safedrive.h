/*
 * ============================================================================
 * Fichier     : safedrive.h
 * Projet      : SafeDrive-HW — Superviseur Materiel Fail-Safe & Firmware C
 * Standard    : ISO C99 (100% Langage C pur, sans dependance C++)
 *
 * Description :
 *   Structures de donnees et prototypes de la machine a etats finis (FSM) du
 *   microcontroleur ainsi que du modele numerique de reference des 3 blocs
 *   materiels (Voteur TMR 2/3, Watchdog synchrone 2-bits + RS, Interlock).
 * ============================================================================
 */

#ifndef SAFEDRIVE_H
#define SAFEDRIVE_H

#include <stdint.h>

/* Etats de la machine a etats finis (FSM) du controleur moteur */
typedef enum {
    STATE_IDLE = 0,          /* Arret normal         : CMD = (0, 0) */
    STATE_DRIVE_FWD,         /* Marche avant         : CMD = (1, 0) */
    STATE_DRIVE_REV,         /* Marche arriere       : CMD = (0, 1) */
    STATE_FAULT_SHORT_TEST   /* Injection bug C      : CMD = (1, 1) */
} DriveState_t;

/* Entrees du superviseur materiel numerique (8 signaux binaires) */
typedef struct {
    uint8_t s1;              /* Capteur obstacle frontal 1 (0 ou 1) */
    uint8_t s2;              /* Capteur obstacle frontal 2 (0 ou 1) */
    uint8_t s3;              /* Capteur obstacle frontal 3 (0 ou 1) */
    uint8_t cmd_fwd;         /* Consigne logicielle Marche Avant (F) */
    uint8_t cmd_rev;         /* Consigne logicielle Marche Arriere (R) */
    uint8_t wdt_clk;         /* Horloge materielle externe du Watchdog */
    uint8_t heartbeat_mcu;   /* Impulsion de vie issue du programme C */
    uint8_t manual_reset;    /* Bouton physique de rearmement operateur */
} SafeDriveInputs_t;

/* Sorties du superviseur materiel numerique (8 signaux binaires) */
typedef struct {
    uint8_t obs_valid;       /* Obstacle confirme par majorite 2/3 (O) */
    uint8_t sensor_fault;    /* Discordance detectee entre capteurs */
    uint8_t cnt_q1;          /* Bit de poids fort du compteur 2 bits */
    uint8_t cnt_q0;          /* Bit de poids faible du compteur 2 bits */
    uint8_t wdt_fault;       /* Sortie verrouillee de la bascule RS (W) */
    uint8_t mosfet_fwd;      /* Commande autorisee vers MOSFET Avant */
    uint8_t mosfet_rev;      /* Commande autorisee vers MOSFET Arriere */
    uint8_t sys_alarm;       /* Alarme materielle globale */
} SafeDriveOutputs_t;

/* Registres internes des elements sequentiels (Bascules D0, D1 et Latch RS) */
typedef struct {
    uint8_t q1;              /* Etat courant de la bascule D1 */
    uint8_t q0;              /* Etat courant de la bascule D0 */
    uint8_t prev_clk;        /* Niveau precedent de WDT_CLK (front montant) */
    uint8_t rs_latch;        /* Etat memorise par la bascule RS (WDT_FAULT) */
} SafeDriveSeqState_t;

/* Prototypes de la logique de commande C (MCU) */
DriveState_t safedrive_fsm_next_mode(DriveState_t current);
void         safedrive_fsm_commands(DriveState_t state, uint8_t *cmd_fwd, uint8_t *cmd_rev);
const char  *safedrive_state_name(DriveState_t state);
int8_t       safedrive_identify_faulty_sensor(uint8_t s1, uint8_t s2, uint8_t s3);

/* Prototypes du modele numerique exact des 3 blocs materiels */
void safedrive_hw_init(SafeDriveSeqState_t *seq);
void safedrive_hw_step(SafeDriveSeqState_t *seq,
                       const SafeDriveInputs_t *in,
                       SafeDriveOutputs_t *out);

#endif /* SAFEDRIVE_H */
