/*
 * ============================================================================
 * Projet      : SafeDrive-HW — Superviseur Materiel Fail-Safe & Firmware C
 * Auteur      : Abderrahman Azzik (ENSA Berrechid)
 * Cible       : ATmega328P (Arduino Uno) + Circuit Logique Externe (Wokwi)
 *
 * Description :
 *   Firmware embarque en C (machine a etats finis deterministe) couple a un
 *   superviseur materiel externe en portes logiques, compteur synchrone 2-bits
 *   et bascule RS :
 *     1. Voteur Majoritaire TMR (2-sur-3) sur les capteurs S1, S2, S3
 *     2. Watchdog Materiel externe (attend une impulsion HEARTBEAT periodique)
 *     3. Verrouillage Materiel Pont en H (Karnaugh) anti-court-circuit (Shoot-Through)
 *
 *   Inclut un panneau d'injection de pannes (court-circuit logiciel & crash CPU)
 *   pour prouver que l'electronique numerique sauve l'actionneur en temps reel.
 * ============================================================================
 */

#include <Arduino.h>
#include <stdint.h>
#include <stdbool.h>

/* -------------------- Brochage Materiel (GPIO Mapping) -------------------- */
/* Entrees Capteurs Redondants (lus aussi en direct par le Voteur TMR materiel) */
#define PIN_S1              2
#define PIN_S2              3
#define PIN_S3              4

/* Boutons Operateur & Injection de Pannes (actifs a l'etat BAS : INPUT_PULLUP) */
#define PIN_BTN_MODE        5   /* Bleu   : Cycle ARRET -> AVANT -> ARRIERE   */
#define PIN_BTN_BUG_SHORT   6   /* Orange : Injecte bug C (FWD=1 et REV=1)    */
#define PIN_BTN_BUG_FREEZE  7   /* Rouge  : Injecte crash CPU while(1)        */

/* Bouton de Rearmement Materiel (actif a l'etat HAUT avec pull-down 10k)     */
#define PIN_MANUAL_RESET    8   /* Vert   : Reset bascule RS Watchdog & MCU   */

/* Sorties du Microcontroleur vers le Superviseur Logique Materiel            */
#define PIN_HEARTBEAT       9   /* Impulsion de vie vers le compteur Watchdog */
#define PIN_CMD_FWD         10  /* Commande logique Marche Avant (F)          */
#define PIN_CMD_REV         11  /* Commande logique Marche Arriere (R)        */

/* Retours de Diagnostic depuis les Portes Logiques Materielles               */
#define PIN_HW_OBS_VALID    12  /* Sortie du Voteur Majoritaire TMR 2/3       */
#define PIN_HW_SENSOR_FAULT 13  /* Sortie XOR de discordance capteurs         */
#define PIN_HW_WDT_FAULT    A0  /* Sortie Q de la bascule RS Watchdog         */
#define PIN_HW_MOSFET_FWD   A1  /* Commande reelle autorisee vers MOSFET FWD  */
#define PIN_HW_MOSFET_REV   A2  /* Commande reelle autorisee vers MOSFET REV  */
#define PIN_HW_SYS_ALARM    A3  /* Sortie Alarme Materielle Globale           */

/* -------------------- Constantes Temps Reel (ms) -------------------------- */
#define HEARTBEAT_PERIOD_MS 150UL
#define HEARTBEAT_PULSE_MS  15UL
#define DEBOUNCE_DELAY_MS   180UL
#define TELEMETRY_PERIOD_MS 500UL

/* -------------------- Machine a Etats Finis (FSM) ------------------------- */
typedef enum {
    STATE_IDLE = 0,         /* Moteur a l'arret : CMD = (0, 0)                */
    STATE_DRIVE_FWD,        /* Marche avant     : CMD = (1, 0)                */
    STATE_DRIVE_REV,        /* Marche arriere   : CMD = (0, 1) (degagement)   */
    STATE_FAULT_SHORT_TEST  /* Injection bug C  : CMD = (1, 1) Shoot-Through! */
} DriveState_t;

static DriveState_t g_state = STATE_DRIVE_FWD;
static uint32_t g_last_heartbeat_ms = 0;
static uint32_t g_last_btn_ms       = 0;
static uint32_t g_last_telemetry_ms = 0;

/* -------------------- Prototypes des Fonctions C -------------------------- */
static void emit_heartbeat_pulse(void);
static void apply_mcu_commands(DriveState_t state);
static const char* state_to_string(DriveState_t state);
static int8_t identify_faulty_sensor(uint8_t s1, uint8_t s2, uint8_t s3);
static void print_telemetry(void);
static void simulate_cpu_freeze_until_reset(void);

/* ========================================================================== */
/* Initialisation Materielle                                                  */
/* ========================================================================== */
void setup(void) {
    Serial.begin(115200);

    /* Configuration des entrees */
    pinMode(PIN_S1, INPUT);
    pinMode(PIN_S2, INPUT);
    pinMode(PIN_S3, INPUT);

    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    pinMode(PIN_BTN_BUG_SHORT, INPUT_PULLUP);
    pinMode(PIN_BTN_BUG_FREEZE, INPUT_PULLUP);
    pinMode(PIN_MANUAL_RESET, INPUT);

    /* Retours logiques du superviseur materiel */
    pinMode(PIN_HW_OBS_VALID, INPUT);
    pinMode(PIN_HW_SENSOR_FAULT, INPUT);
    pinMode(PIN_HW_WDT_FAULT, INPUT);
    pinMode(PIN_HW_MOSFET_FWD, INPUT);
    pinMode(PIN_HW_MOSFET_REV, INPUT);
    pinMode(PIN_HW_SYS_ALARM, INPUT);

    /* Configuration des sorties de commande */
    pinMode(PIN_HEARTBEAT, OUTPUT);
    pinMode(PIN_CMD_FWD, OUTPUT);
    pinMode(PIN_CMD_REV, OUTPUT);

    digitalWrite(PIN_HEARTBEAT, LOW);
    apply_mcu_commands(g_state);
    emit_heartbeat_pulse();

    Serial.println(F("================================================================"));
    Serial.println(F(" SafeDrive-HW | Superviseur Materiel Fail-Safe + Firmware C     "));
    Serial.println(F(" - Interrupteurs S1..S3 : Tester le Voteur TMR 2/3 & Obstacle   "));
    Serial.println(F(" - Bouton BLEU          : Changer Mode (AVANT / ARRIERE / STOP) "));
    Serial.println(F(" - Bouton ORANGE        : Injecter Bug Court-Circuit C (1, 1)   "));
    Serial.println(F(" - Bouton ROUGE         : Injecter Crash CPU while(1)           "));
    Serial.println(F(" - Bouton VERT          : MANUAL_RESET (Rearmement Materiel)    "));
    Serial.println(F("================================================================"));
}

/* ========================================================================== */
/* Boucle Temps Reel Non-Bloquante                                            */
/* ========================================================================== */
void loop(void) {
    uint32_t now = millis();

    /* 1. Entretien periodique du Watchdog Materiel (remise a 00 du compteur) */
    if ((now - g_last_heartbeat_ms) >= HEARTBEAT_PERIOD_MS) {
        g_last_heartbeat_ms = now;
        emit_heartbeat_pulse();
    }

    /* 2. Lecture des boutons avec anti-rebond temporel (Debounce) */
    if ((now - g_last_btn_ms) >= DEBOUNCE_DELAY_MS) {

        /* Bouton BLEU : Changement normal de consigne moteur */
        if (digitalRead(PIN_BTN_MODE) == LOW) {
            g_last_btn_ms = now;
            if (g_state == STATE_IDLE) {
                g_state = STATE_DRIVE_FWD;
            } else if (g_state == STATE_DRIVE_FWD) {
                g_state = STATE_DRIVE_REV;
            } else {
                g_state = STATE_IDLE;
            }
            apply_mcu_commands(g_state);
            Serial.print(F("[FSM] Nouveau mode normal -> "));
            Serial.println(state_to_string(g_state));
        }

        /* Bouton ORANGE : Injection d'un bug logiciel critique (FWD=1, REV=1) */
        else if (digitalRead(PIN_BTN_BUG_SHORT) == LOW) {
            g_last_btn_ms = now;
            if (g_state != STATE_FAULT_SHORT_TEST) {
                g_state = STATE_FAULT_SHORT_TEST;
                Serial.println(F("\n[INJECTION PANNE #1] Bug C critique : envoi simultane CMD_FWD=1 et CMD_REV=1 !"));
                Serial.println(F(" -> Verification de l'Interlock Materiel Karnaugh (doit forcer MOSFET=(0,0))..."));
            } else {
                g_state = STATE_DRIVE_FWD;
                Serial.println(F("[FIN TEST PANNE #1] Retour a une consigne C saine (DRIVE_FWD)."));
            }
            apply_mcu_commands(g_state);
        }

        /* Bouton ROUGE : Injection d'un crash CPU (boucle infinie sans Heartbeat) */
        else if (digitalRead(PIN_BTN_BUG_FREEZE) == LOW) {
            g_last_btn_ms = now;
            simulate_cpu_freeze_until_reset();
        }

        /* Bouton VERT : Rearmement manuel operateur */
        else if (digitalRead(PIN_MANUAL_RESET) == HIGH) {
            g_last_btn_ms = now;
            g_state = STATE_IDLE;
            apply_mcu_commands(g_state);
            emit_heartbeat_pulse();
            Serial.println(F("[RESET] Rearmement operateur MANUAL_RESET -> Etat sur (STATE_IDLE)."));
        }
    }

    /* 3. Telemetrie et diagnostic croise Logiciel / Materiel */
    if ((now - g_last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
        g_last_telemetry_ms = now;
        print_telemetry();
    }
}

/* ========================================================================== */
/* Fonctions Internes                                                         */
/* ========================================================================== */

static void emit_heartbeat_pulse(void) {
    digitalWrite(PIN_HEARTBEAT, HIGH);
    delay(HEARTBEAT_PULSE_MS);
    digitalWrite(PIN_HEARTBEAT, LOW);
}

static void apply_mcu_commands(DriveState_t state) {
    switch (state) {
        case STATE_DRIVE_FWD:
            digitalWrite(PIN_CMD_FWD, HIGH);
            digitalWrite(PIN_CMD_REV, LOW);
            break;

        case STATE_DRIVE_REV:
            digitalWrite(PIN_CMD_FWD, LOW);
            digitalWrite(PIN_CMD_REV, HIGH);
            break;

        case STATE_FAULT_SHORT_TEST:
            /* COMMANDE SUICIDE (Shoot-Through) volontairement envoyee au materiel */
            digitalWrite(PIN_CMD_FWD, HIGH);
            digitalWrite(PIN_CMD_REV, HIGH);
            break;

        case STATE_IDLE:
        default:
            digitalWrite(PIN_CMD_FWD, LOW);
            digitalWrite(PIN_CMD_REV, LOW);
            break;
    }
}

static const char* state_to_string(DriveState_t state) {
    switch (state) {
        case STATE_IDLE:             return "IDLE (0,0)";
        case STATE_DRIVE_FWD:        return "DRIVE_FWD (1,0)";
        case STATE_DRIVE_REV:        return "DRIVE_REV (0,1)";
        case STATE_FAULT_SHORT_TEST: return "BUG_SHORT_CIRCUIT (1,1)!";
        default:                     return "UNKNOWN";
    }
}

/* Identifie quel capteur contredit la majorite 2/3 (0 = aucun, 1..3 = S1..S3) */
static int8_t identify_faulty_sensor(uint8_t s1, uint8_t s2, uint8_t s3) {
    if ((s1 == s2) && (s2 == s3)) {
        return 0; /* Unanimite parfaite */
    }
    if (s2 == s3) return 1; /* S1 contredit S2 et S3 */
    if (s1 == s3) return 2; /* S2 contredit S1 et S3 */
    return 3;               /* S3 contredit S1 et S2 */
}

static void simulate_cpu_freeze_until_reset(void) {
    Serial.println(F("\n[INJECTION PANNE #2] CRASH CPU SIMULE : entree dans while(1) infini !"));
    Serial.println(F(" -> Le code C est fige sur sa derniere commande moteur et n'envoie plus HEARTBEAT."));
    Serial.println(F(" -> Observez les LEDs jaunes du compteur 2-bits (01 -> 10 -> 11 en 1.5 s) :"));
    Serial.println(F("    la bascule RS WDT_FAULT va couper les MOSFET materiellement !"));
    Serial.println(F(" -> Appuyez ensuite sur le bouton VERT (MANUAL_RESET) pour rearmer.\n"));
    Serial.flush();

    /* Boucle bloquante reelle : aucun Heartbeat n'est emis ! */
    while (digitalRead(PIN_MANUAL_RESET) == LOW) {
        /* CPU fige : seul le circuit logique externe protege le moteur */
    }

    /* Sortie du freeze apres appui physique sur MANUAL_RESET */
    g_state = STATE_IDLE;
    apply_mcu_commands(g_state);
    delay(50);
    emit_heartbeat_pulse();
    Serial.println(F("[RECOVERY] Signal MANUAL_RESET recu ! Watchdog rearme, moteur coupe en securite (IDLE).\n"));
}

static void print_telemetry(void) {
    uint8_t s1 = (uint8_t)digitalRead(PIN_S1);
    uint8_t s2 = (uint8_t)digitalRead(PIN_S2);
    uint8_t s3 = (uint8_t)digitalRead(PIN_S3);

    uint8_t hw_obs   = (uint8_t)digitalRead(PIN_HW_OBS_VALID);
    uint8_t hw_sf    = (uint8_t)digitalRead(PIN_HW_SENSOR_FAULT);
    uint8_t hw_wdt   = (uint8_t)digitalRead(PIN_HW_WDT_FAULT);
    uint8_t hw_mfwd  = (uint8_t)digitalRead(PIN_HW_MOSFET_FWD);
    uint8_t hw_mrev  = (uint8_t)digitalRead(PIN_HW_MOSFET_REV);
    uint8_t hw_alarm = (uint8_t)digitalRead(PIN_HW_SYS_ALARM);

    Serial.print(F("FSM="));
    Serial.print(state_to_string(g_state));
    Serial.print(F(" | S=("));
    Serial.print(s1); Serial.print(',');
    Serial.print(s2); Serial.print(',');
    Serial.print(s3);
    Serial.print(F(") -> TMR_OBS="));
    Serial.print(hw_obs);

    if (hw_sf) {
        int8_t bad = identify_faulty_sensor(s1, s2, s3);
        Serial.print(F(" [WARN: S"));
        Serial.print(bad);
        Serial.print(F(" discordant!]"));
    }

    Serial.print(F(" | MOSFET_HW=("));
    Serial.print(hw_mfwd); Serial.print(',');
    Serial.print(hw_mrev);
    Serial.print(F(") | WDT="));
    Serial.print(hw_wdt);
    Serial.print(F(" | ALARM="));
    Serial.println(hw_alarm);

    if (g_state == STATE_FAULT_SHORT_TEST && hw_mfwd == 0 && hw_mrev == 0) {
        Serial.println(F("   >>> PREUVE MATERIELLE : Court-circuit C (1,1) bloque par les portes Karnaugh !"));
    } else if (g_state == STATE_DRIVE_FWD && hw_obs == 1 && hw_mfwd == 0) {
        Serial.println(F("   >>> SECURITE OBSTACLE : Marche avant coupee materiellement (marche arriere reste permise)."));
    }
}
