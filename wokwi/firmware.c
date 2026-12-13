/*
 * ============================================================================
 * Fichier     : firmware.c
 * Projet      : SafeDrive-HW — Firmware Embarque 100% Langage C (AVR ATmega328P)
 * Standard    : ISO C99 / AVR-Libc (sans Arduino.h, sans Serial C++, 100% C)
 * Cible       : ATmega328P (16 MHz) + Superviseur Logique Externe sous Wokwi
 *
 * Description :
 *   Programme embarque ecrit integralement en langage C (point d'entree
 *   standard int main(void), registres GPIO PORTB/PORTC/PORTD, Timer0 1 kHz
 *   et transmission UART 115200 bauds via vsnprintf en C standard) :
 *     - Machine a etats finis (IDLE / DRIVE_FWD / DRIVE_REV / SHORT_TEST)
 *     - Generation periodique de l'impulsion HEARTBEAT_MCU (15 ms / 150 ms)
 *     - Injection de pannes logicielles (court-circuit 1,1 et gel while(1))
 *     - Relecture et diagnostic croise des portes logiques externes
 * ============================================================================
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>

/* -------------------- Correspondance des Broches ATmega328P --------------- */
/* PORTD (Broches numeriques D2..D7) */
#define BIT_S1              PD2     /* D2 : Capteur obstacle 1                */
#define BIT_S2              PD3     /* D3 : Capteur obstacle 2                */
#define BIT_S3              PD4     /* D4 : Capteur obstacle 3                */
#define BIT_BTN_MODE        PD5     /* D5 : Bouton Bleu (pull-up interne)     */
#define BIT_BTN_BUG_SHORT   PD6     /* D6 : Bouton Orange (bug C 1,1)         */
#define BIT_BTN_BUG_FREEZE  PD7     /* D7 : Bouton Rouge (crash CPU while(1)) */

/* PORTB (Broches numeriques D8..D13) */
#define BIT_MANUAL_RESET    PB0     /* D8 : Bouton Vert (rearmement RS)       */
#define BIT_HEARTBEAT       PB1     /* D9 : Sortie impulsion HEARTBEAT_MCU    */
#define BIT_CMD_FWD         PB2     /* D10: Sortie consigne Marche Avant (F)  */
#define BIT_CMD_REV         PB3     /* D11: Sortie consigne Marche Arriere(R) */
#define BIT_HW_OBS_VALID    PB4     /* D12: Retour materiel OBS_VALID (O)     */
#define BIT_HW_SENSOR_FAULT PB5     /* D13: Retour materiel SENSOR_FAULT      */

/* PORTC (Broches A0..A3 utilisees en entrees logiques) */
#define BIT_HW_WDT_FAULT    PC0     /* A0 : Retour bascule RS WDT_FAULT (W)   */
#define BIT_HW_MOSFET_FWD   PC1     /* A1 : Retour commande reelle MOSFET_FWD */
#define BIT_HW_MOSFET_REV   PC2     /* A2 : Retour commande reelle MOSFET_REV */
#define BIT_HW_SYS_ALARM    PC3     /* A3 : Retour alarme globale SYS_ALARM   */

/* -------------------- Constantes Temporelles (ms) ------------------------- */
#define HEARTBEAT_PERIOD_MS 150UL
#define DEBOUNCE_DELAY_MS   180UL
#define TELEMETRY_PERIOD_MS 500UL

/* -------------------- Machine a Etats Finis (FSM) ------------------------- */
typedef enum {
    STATE_IDLE = 0,
    STATE_DRIVE_FWD,
    STATE_DRIVE_REV,
    STATE_FAULT_SHORT_TEST
} DriveState_t;

static volatile uint32_t g_millis_ticks = 0UL;
static DriveState_t      g_state        = STATE_DRIVE_FWD;

/* ========================================================================== */
/* Couche Materielle Bas-Niveau en C Pur (Timer0, GPIO, UART 115200 bauds)    */
/* ========================================================================== */

/* Interruption Timer0 Compare Match A toutes les 1 ms (16 MHz / 64 / 250) */
ISR(TIMER0_COMPA_vect)
{
    ++g_millis_ticks;
}

static void timer0_init_1khz(void)
{
    TCCR0A = (uint8_t)(1U << WGM01);              /* Mode CTC                 */
    TCCR0B = (uint8_t)((1U << CS01) | (1U << CS00)); /* Prescaler = 64        */
    OCR0A  = 249U;                                /* 250 ticks = 1.000 ms     */
    TIMSK0 = (uint8_t)(1U << OCIE0A);             /* Active IRQ Compare A     */
}

static uint32_t millis_now(void)
{
    uint32_t m;
    uint8_t sreg = SREG;
    cli();
    m = g_millis_ticks;
    SREG = sreg;
    return m;
}

static void uart_init_115200(void)
{
    /* Mode double vitesse U2X0 : UBRR0 = 16000000 / (8 * 115200) - 1 = 16 */
    UCSR0A = (uint8_t)(1U << U2X0);
    UBRR0H = 0U;
    UBRR0L = 16U;
    UCSR0B = (uint8_t)(1U << TXEN0);
    UCSR0C = (uint8_t)((1U << UCSZ01) | (1U << UCSZ00)); /* 8N1 */
}

static void uart_putc(char c)
{
    if (c == '\n') {
        while ((UCSR0A & (1U << UDRE0)) == 0U) { }
        UDR0 = '\r';
    }
    while ((UCSR0A & (1U << UDRE0)) == 0U) { }
    UDR0 = (uint8_t)c;
}

static void uart_printf(const char *fmt, ...)
{
    char buf[160];
    va_list args;
    int i;

    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    for (i = 0; buf[i] != '\0'; ++i) {
        uart_putc(buf[i]);
    }
}

static void gpio_init(void)
{
    /* PORTD : D2..D7 en entrees ; pull-up interne active sur boutons D5..D7 */
    DDRD  &= (uint8_t)~((1U << BIT_S1) | (1U << BIT_S2) | (1U << BIT_S3) |
                        (1U << BIT_BTN_MODE) | (1U << BIT_BTN_BUG_SHORT) |
                        (1U << BIT_BTN_BUG_FREEZE));
    PORTD |= (uint8_t)((1U << BIT_BTN_MODE) | (1U << BIT_BTN_BUG_SHORT) |
                       (1U << BIT_BTN_BUG_FREEZE));

    /* PORTB : D9..D11 en sorties ; D8, D12, D13 en entrees */
    DDRB  |= (uint8_t)((1U << BIT_HEARTBEAT) | (1U << BIT_CMD_FWD) | (1U << BIT_CMD_REV));
    DDRB  &= (uint8_t)~((1U << BIT_MANUAL_RESET) | (1U << BIT_HW_OBS_VALID) |
                        (1U << BIT_HW_SENSOR_FAULT));
    PORTB &= (uint8_t)~((1U << BIT_HEARTBEAT) | (1U << BIT_CMD_FWD) | (1U << BIT_CMD_REV));

    /* PORTC : A0..A3 en entrees logiques */
    DDRC  &= (uint8_t)~((1U << BIT_HW_WDT_FAULT) | (1U << BIT_HW_MOSFET_FWD) |
                        (1U << BIT_HW_MOSFET_REV) | (1U << BIT_HW_SYS_ALARM));
}

static uint8_t read_bit(uint8_t pin_reg, uint8_t bit)
{
    return (uint8_t)((pin_reg >> bit) & 1U);
}

/* ========================================================================== */
/* Logique Metier du Controleur & Diagnostic Croise                           */
/* ========================================================================== */

static void emit_heartbeat_pulse(void)
{
    PORTB |= (uint8_t)(1U << BIT_HEARTBEAT);
    _delay_ms(15);
    PORTB &= (uint8_t)~(1U << BIT_HEARTBEAT);
}

static void apply_mcu_commands(DriveState_t state)
{
    switch (state) {
        case STATE_DRIVE_FWD:
            PORTB |=  (uint8_t)(1U << BIT_CMD_FWD);
            PORTB &= (uint8_t)~(1U << BIT_CMD_REV);
            break;

        case STATE_DRIVE_REV:
            PORTB &= (uint8_t)~(1U << BIT_CMD_FWD);
            PORTB |=  (uint8_t)(1U << BIT_CMD_REV);
            break;

        case STATE_FAULT_SHORT_TEST:
            /* Commande suicide (1, 1) envoyee volontairement au Bloc 3 */
            PORTB |= (uint8_t)((1U << BIT_CMD_FWD) | (1U << BIT_CMD_REV));
            break;

        case STATE_IDLE:
        default:
            PORTB &= (uint8_t)~((1U << BIT_CMD_FWD) | (1U << BIT_CMD_REV));
            break;
    }
}

static const char *state_to_string(DriveState_t state)
{
    switch (state) {
        case STATE_IDLE:             return "IDLE (0,0)";
        case STATE_DRIVE_FWD:        return "DRIVE_FWD (1,0)";
        case STATE_DRIVE_REV:        return "DRIVE_REV (0,1)";
        case STATE_FAULT_SHORT_TEST: return "BUG_SHORT_CIRCUIT (1,1)!";
        default:                     return "UNKNOWN";
    }
}

static int8_t identify_faulty_sensor(uint8_t s1, uint8_t s2, uint8_t s3)
{
    if ((s1 == s2) && (s2 == s3)) {
        return 0;
    }
    if (s2 == s3) {
        return 1;
    }
    if (s1 == s3) {
        return 2;
    }
    return 3;
}

static void simulate_cpu_freeze_until_reset(void)
{
    uart_printf("\n[INJECTION PANNE #2] CRASH CPU SIMULE : entree dans while(1) infini !\n");
    uart_printf(" -> Le code C est fige sur sa derniere consigne et n'emet plus HEARTBEAT.\n");
    uart_printf(" -> Compteur 2 bits : 01 -> 10 -> 11 => verrouillage bascule RS WDT_FAULT !\n");
    uart_printf(" -> Appuyez sur le bouton VERT (MANUAL_RESET) pour rearmer.\n\n");

    /* Boucle bloquante reelle sans emission de Heartbeat */
    while (read_bit(PINB, BIT_MANUAL_RESET) == 0U) {
        /* CPU bloque : seul le circuit logique externe coupe les MOSFET */
    }

    g_state = STATE_IDLE;
    apply_mcu_commands(g_state);
    _delay_ms(50);
    emit_heartbeat_pulse();
    uart_printf("[RECOVERY] Signal MANUAL_RESET recu : Watchdog rearme, retour a STATE_IDLE.\n\n");
}

static void print_telemetry(void)
{
    uint8_t s1       = read_bit(PIND, BIT_S1);
    uint8_t s2       = read_bit(PIND, BIT_S2);
    uint8_t s3       = read_bit(PIND, BIT_S3);
    uint8_t hw_obs   = read_bit(PINB, BIT_HW_OBS_VALID);
    uint8_t hw_sf    = read_bit(PINB, BIT_HW_SENSOR_FAULT);
    uint8_t hw_wdt   = read_bit(PINC, BIT_HW_WDT_FAULT);
    uint8_t hw_mfwd  = read_bit(PINC, BIT_HW_MOSFET_FWD);
    uint8_t hw_mrev  = read_bit(PINC, BIT_HW_MOSFET_REV);
    uint8_t hw_alarm = read_bit(PINC, BIT_HW_SYS_ALARM);

    uart_printf("FSM=%s | S=(%u,%u,%u) -> TMR_OBS=%u",
                state_to_string(g_state), s1, s2, s3, hw_obs);

    if (hw_sf != 0U) {
        int8_t bad = identify_faulty_sensor(s1, s2, s3);
        uart_printf(" [WARN: S%d discordant]", (int)bad);
    }

    uart_printf(" | MOSFET_HW=(%u,%u) | WDT=%u | ALARM=%u\n",
                hw_mfwd, hw_mrev, hw_wdt, hw_alarm);

    if ((g_state == STATE_FAULT_SHORT_TEST) && (hw_mfwd == 0U) && (hw_mrev == 0U)) {
        uart_printf("   >> [PROTECTION ACTIVE] Court-circuit C (1,1) bloque par Karnaugh !\n");
    } else if ((g_state == STATE_DRIVE_FWD) && (hw_obs == 1U) && (hw_mfwd == 0U)) {
        uart_printf("   >> [SECURITE OBSTACLE] Marche avant coupee (recul reste autorise).\n");
    }
}

/* ========================================================================== */
/* Point d'Entree Principal en Langage C Standard                             */
/* ========================================================================== */

int main(void)
{
    uint32_t last_heartbeat_ms = 0UL;
    uint32_t last_btn_ms       = 0UL;
    uint32_t last_telemetry_ms = 0UL;

    gpio_init();
    timer0_init_1khz();
    uart_init_115200();
    sei();

    apply_mcu_commands(g_state);
    emit_heartbeat_pulse();

    uart_printf("================================================================\n");
    uart_printf(" SafeDrive-HW | Superviseur Materiel Fail-Safe + Firmware C99\n");
    uart_printf(" - Interrupteurs S1..S3 : Voteur TMR 2/3 & Obstacle\n");
    uart_printf(" - Bouton BLEU          : Mode (DRIVE_FWD / DRIVE_REV / IDLE)\n");
    uart_printf(" - Bouton ORANGE        : Injection Bug Court-Circuit C (1,1)\n");
    uart_printf(" - Bouton ROUGE         : Injection Crash CPU while(1)\n");
    uart_printf(" - Bouton VERT          : MANUAL_RESET (Rearmement Materiel)\n");
    uart_printf("================================================================\n");

    for (;;) {
        uint32_t now = millis_now();

        /* 1. Entretien periodique du Watchdog Materiel */
        if ((now - last_heartbeat_ms) >= HEARTBEAT_PERIOD_MS) {
            last_heartbeat_ms = now;
            emit_heartbeat_pulse();
        }

        /* 2. Lecture des boutons avec anti-rebond temporel */
        if ((now - last_btn_ms) >= DEBOUNCE_DELAY_MS) {
            if (read_bit(PIND, BIT_BTN_MODE) == 0U) {
                last_btn_ms = now;
                if (g_state == STATE_IDLE) {
                    g_state = STATE_DRIVE_FWD;
                } else if (g_state == STATE_DRIVE_FWD) {
                    g_state = STATE_DRIVE_REV;
                } else {
                    g_state = STATE_IDLE;
                }
                apply_mcu_commands(g_state);
                uart_printf("[FSM] Nouveau mode -> %s\n", state_to_string(g_state));
            } else if (read_bit(PIND, BIT_BTN_BUG_SHORT) == 0U) {
                last_btn_ms = now;
                if (g_state != STATE_FAULT_SHORT_TEST) {
                    g_state = STATE_FAULT_SHORT_TEST;
                    uart_printf("\n[INJECTION PANNE #1] Bug C critique : CMD_FWD=1 et CMD_REV=1 !\n");
                } else {
                    g_state = STATE_DRIVE_FWD;
                    uart_printf("[FIN TEST PANNE #1] Retour a DRIVE_FWD.\n");
                }
                apply_mcu_commands(g_state);
            } else if (read_bit(PIND, BIT_BTN_BUG_FREEZE) == 0U) {
                last_btn_ms = now;
                simulate_cpu_freeze_until_reset();
            } else if (read_bit(PINB, BIT_MANUAL_RESET) == 1U) {
                last_btn_ms = now;
                g_state = STATE_IDLE;
                apply_mcu_commands(g_state);
                emit_heartbeat_pulse();
                uart_printf("[RESET] Rearmement MANUAL_RESET -> STATE_IDLE.\n");
            }
        }

        /* 3. Telemetrie periodique sur UART */
        if ((now - last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
            last_telemetry_ms = now;
            print_telemetry();
        }
    }

    return 0;
}
