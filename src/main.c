/*
 * 8051 LED Control Refactor
 * -------------------------
 * This module implements a debounced button interrupt that toggles between two LED modes:
 *  - Mode 0: LED chase animation across port P2
 *  - Mode 1: Fixed LED pattern output on port P2
 *
 * Improvements over the legacy implementation:
 *  - Robust debounce gating with a state machine and timer-based delay (20-30 ms)
 *  - Configurable LED speed, initial pattern, fixed pattern, and chase direction
 *  - Clear separation of responsibilities across helper functions
 *  - Comprehensive English documentation for register assignments and control flow
 *
 * The implementation targets an 8051 MCU running at 11.0592 MHz. Timer0 generates a 1 ms tick
 * used for both the LED animation scheduler and the button debounce window.
 */

#include <reg52.h>

/*-----------------------------------------------------------------------------
 * Configuration constants
 *---------------------------------------------------------------------------*/
#define SYSTEM_CLOCK_HZ     11059200UL   /* Assumed crystal frequency for timing calculations */
#define LED_SPEED           (200U)       /* LED chase frame delay in milliseconds (default 300 ms previously) */
#define DEBOUNCE_DELAY      (25U)        /* Debounce confirmation window in milliseconds (default 10 ms previously) */
#define LED_PATTERN         (0xFEU)      /* Starting LED pattern for the animation (active-low, first LED on) */
#define FIXED_MODE_LEDS     (0x03U)      /* Fixed pattern applied while in Mode 1 */

/* Direction options for compile-time configuration */
typedef enum {
    LED_DIRECTION_RIGHT = 0,            /* Shift active LED towards the LSB (right on binary representation) */
    LED_DIRECTION_LEFT  = 1             /* Shift active LED towards the MSB (left on binary representation)  */
} LedDirection;

#define LED_DIRECTION_DEFAULT LED_DIRECTION_RIGHT

/* Derived timer reload values for a 1 ms tick (16-bit Timer0, mode 1) */
#define TIMER_TICKS_PER_MS   (SYSTEM_CLOCK_HZ / 12UL / 1000UL)
#define TIMER0_RELOAD_VALUE  (65536UL - TIMER_TICKS_PER_MS)
#define TIMER0_RELOAD_HIGH   ((unsigned char)(TIMER0_RELOAD_VALUE >> 8))
#define TIMER0_RELOAD_LOW    ((unsigned char)(TIMER0_RELOAD_VALUE & 0xFF))

/* Sanity compile-time checks */
#if (TIMER_TICKS_PER_MS == 0)
#error "SYSTEM_CLOCK_HZ is too low to generate a 1 ms timer tick."
#endif

/*---------------------------------------------------------------------------
 * Type definitions
 *-------------------------------------------------------------------------*/
typedef enum {
    MODE_ANIMATION = 0,
    MODE_FIXED     = 1
} OperatingMode;

/*---------------------------------------------------------------------------
 * Pin assignments
 *-------------------------------------------------------------------------*/
sbit BUTTON_INT0 = P3^2;                /* External interrupt 0 input (INT0 on pin P3.2) */

/*---------------------------------------------------------------------------
 * Global state (shared between ISR and main context)
 *-------------------------------------------------------------------------*/
static volatile bit g_led_step_due = 0;          /* Raised by Timer0 when the next LED frame is due */
static volatile unsigned int g_led_elapsed_ms = 0;/* Millisecond counter for LED scheduler */

static volatile bit g_debounce_active = 0;       /* True once a button edge is captured */
static volatile bit g_debounce_ready = 0;        /* True when debounce window has elapsed */
static volatile bit g_debounce_wait_release = 0; /* True while waiting for the button to be released */
static volatile unsigned int g_debounce_elapsed_ms = 0; /* Millisecond counter for debounce timing */

static volatile bit g_mode_toggle_requested = 0; /* Set when a validated press requests a mode change */

static OperatingMode g_current_mode = MODE_ANIMATION; /* Active LED mode */
static unsigned char g_led_pattern = LED_PATTERN;      /* Current animation pattern */
static LedDirection g_led_direction = LED_DIRECTION_DEFAULT; /* Active chase direction */
static volatile unsigned int g_led_speed_ms = LED_SPEED;        /* Runtime copy of LED speed for validation */
static const unsigned char g_fixed_mode_pattern = FIXED_MODE_LEDS; /* Constant output for Mode 1 */

/*---------------------------------------------------------------------------
 * Function prototypes
 *-------------------------------------------------------------------------*/
static void initialize_system(void);
static void configure_timer0(void);
static void configure_external_interrupt(void);
static void debounce_check(void);
static void process_mode_change(void);
static void led_update(void);
static void apply_led_output(unsigned char value);
static unsigned char rotate_pattern(unsigned char pattern, LedDirection direction);
static unsigned char sanitize_pattern(unsigned char pattern);
static void reset_debounce_state(void);
static unsigned int enforce_minimum_delay(unsigned int value, unsigned int minimum);

/*---------------------------------------------------------------------------
 * Interrupt service routines
 *-------------------------------------------------------------------------*/
/**
 * External interrupt 0 ISR (falling edge on INT0 / P3.2).
 * Captures the initial button edge, starts the debounce process, and disables further
 * interrupts until the debounce state machine confirms a stable press and release.
 */
void external0_isr(void) interrupt 0
{
    IE0 = 0;                             /* Clear external interrupt 0 flag */

    if (!g_debounce_active) {
        g_debounce_active = 1;
        g_debounce_ready = 0;
        g_debounce_wait_release = 0;
        g_debounce_elapsed_ms = 0;
        EX0 = 0;                         /* Disable INT0 while the debounce routine validates the press */
    }
}

/**
 * Timer0 ISR (1 ms cadence).
 * Drives both the LED animation timing and the debounce confirmation window.
 */
void timer0_isr(void) interrupt 1
{
    TH0 = TIMER0_RELOAD_HIGH;            /* Reload Timer0 for the next 1 ms interval */
    TL0 = TIMER0_RELOAD_LOW;

    /* LED scheduler: raise a flag when the configured delay has elapsed */
    if (g_led_elapsed_ms < g_led_speed_ms) {
        g_led_elapsed_ms++;
        if (g_led_elapsed_ms >= g_led_speed_ms) {
            g_led_elapsed_ms = 0;
            g_led_step_due = 1;
        }
    }

    /* Debounce timing: confirm the press once the delay window has elapsed */
    if (g_debounce_active && !g_debounce_ready) {
        g_debounce_elapsed_ms++;
        if (g_debounce_elapsed_ms >= DEBOUNCE_DELAY) {
            g_debounce_ready = 1;
        }
    }
}

/*---------------------------------------------------------------------------
 * Application entry point
 *-------------------------------------------------------------------------*/
void main(void)
{
    initialize_system();

    while (1) {
        debounce_check();
        process_mode_change();

        if (g_current_mode == MODE_ANIMATION) {
            led_update();
        }
        /* MODE_FIXED drives P2 directly from process_mode_change() */
    }
}

/*---------------------------------------------------------------------------
 * Helper function implementations
 *-------------------------------------------------------------------------*/
/**
 * Initializes port defaults, timers, interrupts, and configuration safeguards.
 */
static void initialize_system(void)
{
    g_led_speed_ms = enforce_minimum_delay(LED_SPEED, 1U);
    g_led_pattern = sanitize_pattern(LED_PATTERN);
    g_led_direction = LED_DIRECTION_DEFAULT;

    P2 = 0xFF;                            /* Ensure all LEDs are off (assuming active-low wiring) */

    configure_timer0();
    configure_external_interrupt();

    apply_led_output(g_led_pattern);      /* Display initial pattern */

    EA = 1;                               /* Enable global interrupts after configuration is complete */
}

/**
 * Configures Timer0 for a 1 ms tick in mode 1 (16-bit timer).
 */
static void configure_timer0(void)
{
    TMOD &= 0xF0;                         /* Preserve Timer1 configuration, clear Timer0 bits */
    TMOD |= 0x01;                         /* Timer0 mode 1: 16-bit timer */

    TH0 = TIMER0_RELOAD_HIGH;
    TL0 = TIMER0_RELOAD_LOW;

    ET0 = 1;                              /* Enable Timer0 interrupt */
    TR0 = 1;                              /* Start Timer0 */
}

/**
 * Configures external interrupt 0 for falling-edge detection on P3.2.
 */
static void configure_external_interrupt(void)
{
    IT0 = 1;                              /* Configure INT0 for edge-triggered mode (falling edge) */
    EX0 = 1;                              /* Enable external interrupt 0 */
}

/**
 * Debounce state machine executed in the main loop.
 *  - Waits for the debounce window to elapse
 *  - Confirms the button level is still asserted
 *  - Requests a mode toggle and waits for release before re-arming INT0
 */
static void debounce_check(void)
{
    if (!g_debounce_active) {
        return;
    }

    if (g_debounce_ready && !g_debounce_wait_release) {
        if (BUTTON_INT0 == 0) {           /* Active-low button: still pressed */
            g_mode_toggle_requested = 1;
            g_debounce_wait_release = 1;
            g_debounce_ready = 0;         /* Prevent repeated toggles while holding the button */
        } else {
            reset_debounce_state();       /* Spurious edge - re-arm interrupt immediately */
        }
    }

    if (g_debounce_wait_release && BUTTON_INT0 == 1) {
        reset_debounce_state();           /* Release detected - ready for the next press */
    }
}

/**
 * Applies pending mode transitions requested by the debounce logic.
 */
static void process_mode_change(void)
{
    if (!g_mode_toggle_requested) {
        return;
    }

    g_mode_toggle_requested = 0;

    if (g_current_mode == MODE_ANIMATION) {
        g_current_mode = MODE_FIXED;
        apply_led_output(g_fixed_mode_pattern);
    } else {
        g_current_mode = MODE_ANIMATION;
        g_led_pattern = sanitize_pattern(g_led_pattern);

        {
            unsigned char interrupt_state = EA;
            EA = 0;
            g_led_elapsed_ms = 0;
            g_led_step_due = 1;           /* Force an immediate animation update after switching */
            EA = interrupt_state;
        }

        apply_led_output(g_led_pattern);
    }
}

/**
 * Updates the LED animation when the timer indicates the next frame is due.
 */
static void led_update(void)
{
    if (!g_led_step_due) {
        return;
    }

    {
        unsigned char interrupt_state = EA; /* Preserve existing interrupt enable state */
        EA = 0;                            /* Protect against race conditions with the timer ISR */
        g_led_step_due = 0;
        EA = interrupt_state;
    }

    g_led_pattern = rotate_pattern(g_led_pattern, g_led_direction);
    g_led_pattern = sanitize_pattern(g_led_pattern);
    apply_led_output(g_led_pattern);
}

/**
 * Writes the provided pattern to the LED port.
 */
static void apply_led_output(unsigned char value)
{
    P2 = value;
}

/**
 * Rotates the animation pattern left or right, preserving bit values.
 */
static unsigned char rotate_pattern(unsigned char pattern, LedDirection direction)
{
    unsigned char result;

    if (direction == LED_DIRECTION_RIGHT) {
        result = (pattern >> 1) | ((pattern & 0x01) ? 0x80 : 0x00);
    } else {
        result = (pattern << 1) | ((pattern & 0x80) ? 0x01 : 0x00);
    }

    return result;
}

/**
 * Ensures the active pattern never becomes all on or all off, which would stall the animation.
 */
static unsigned char sanitize_pattern(unsigned char pattern)
{
    if (pattern == 0x00 || pattern == 0xFF) {
        return LED_PATTERN;
    }

    return pattern;
}

/**
 * Re-arms the debounce logic and re-enables INT0 for the next button press.
 */
static void reset_debounce_state(void)
{
    g_debounce_active = 0;
    g_debounce_ready = 0;
    g_debounce_wait_release = 0;
    g_debounce_elapsed_ms = 0;

    IE0 = 0;                              /* Clear any residual edge flag */
    EX0 = 1;                              /* Re-enable INT0 */
}

/**
 * Prevents misconfiguration by enforcing a minimum delay of one millisecond.
 */
static unsigned int enforce_minimum_delay(unsigned int value, unsigned int minimum)
{
    if (value < minimum) {
        return minimum;
    }

    return value;
}
