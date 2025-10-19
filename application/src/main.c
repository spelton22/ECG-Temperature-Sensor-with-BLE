#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h> 
#include <zephyr/logging/log.h>  // needs CONFIG_LOG=y in your prj.conf
// #include <zephyr/drivers/adc.h> // CONFIG_ADC=y
// #include <zephyr/drivers/pwm.h> // CONFIG_PWM=y
#include <zephyr/smf.h> // CONFIG_SMF=y
#include <zephyr/sys/util_macro.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

// define macros 
#define HEARTBEAT_TOGGLE_INTERVAL_MS 500 
#define LED_BLINK_FREQ_HZ 2 // frequency of blinking for an LED
#define FREQ_UP_INC_HZ 1
#define FREQ_DOWN_INC_HZ 1 
#define ACTION_BUTTON_MIN_THRESHOLD_HZ 1
#define ACTION_BUTTON_MAX_THRESHOLD_HZ 5


// declare function prototypes
void increase_action_led_blink_frequency(void);
void decrease_action_led_blink_frequency(void);
void heartbeat_blink(int64_t current_time);

uint8_t button_events_bit_array = 0x0;

K_EVENT_DEFINE(button_events);
#define SLEEP_BUTTON_EVENT BIT(0)
#define FREQ_UP_BUTTON_EVENT BIT(1)
#define FREQ_DOWN_BUTTON_EVENT BIT(2)
#define RESET_BUTTON_EVENT BIT(3)

//timer functions
void action_timer_expiry_handler(struct k_timer *timer_action);

K_TIMER_DEFINE(timer_action, action_timer_expiry_handler, NULL);

// define globals and DT-based hardware structs
//static const struct gpio_dt_spec heartbeat_led = GPIO_DT_SPEC_GET(DT_ALIAS(heartbeat), gpios);
static const struct gpio_dt_spec sleep_button = GPIO_DT_SPEC_GET(DT_ALIAS(sleepbutton), gpios);
static const struct gpio_dt_spec reset_button = GPIO_DT_SPEC_GET(DT_ALIAS(resetbutton), gpios);
static const struct gpio_dt_spec freq_up_button = GPIO_DT_SPEC_GET(DT_ALIAS(frequpbutton), gpios);
static const struct gpio_dt_spec freq_down_button = GPIO_DT_SPEC_GET(DT_ALIAS(freqdownbutton), gpios);

static const struct gpio_dt_spec heartbeat_led = GPIO_DT_SPEC_GET(DT_ALIAS(heartbeat), gpios);
static const struct gpio_dt_spec iv_pump_led = GPIO_DT_SPEC_GET(DT_ALIAS(ivpump), gpios);
static const struct gpio_dt_spec buzzer_led = GPIO_DT_SPEC_GET(DT_ALIAS(buzzer), gpios);
static const struct gpio_dt_spec error_led = GPIO_DT_SPEC_GET(DT_ALIAS(error), gpios);

// define callback functions
void sleep_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void reset_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void freq_up_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void freq_down_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);

// initialize GPIO Callback Structs
static struct gpio_callback sleep_button_cb;  // example; need one per callback (button)  
static struct gpio_callback reset_button_cb;  // example; need one per callback (button)  
static struct gpio_callback freq_up_button_cb;  // example; need one per callback (button)  
static struct gpio_callback freq_down_button_cb;  // example; need one per callback (button)

struct led {
    int64_t time1;  // int64_t b/c time functions in Zephyr use this type
    int64_t time2;
    bool illuminated; // state of the LED (on/off)
};

struct led heartbeat_led_status = {
    .time1 = 0,
    .time2 = 0,
    .illuminated = false
};

struct led iv_pump_led_status = {
    .time1 = 0,
    .time2 = 0,
    .illuminated = true
};

struct led buzzer_led_status = {
    .time1 = 0,
    .time2 = 0,
    .illuminated = false
};

struct led error_led_status = {
    .time1 = 0,
    .time2 = 0,
    .illuminated = false
};

// int last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;
// int64_t last_action_led_toggle_time = 0;
// int sleep_button_pressed = 0;
// int timer_remaining = 0;
int heartbeat_led_event = 0;
// int action_led_event = 0;

void heartbeat_thread(void *, void *, void *);

K_THREAD_DEFINE(heartbeat_thread_id, 1024, heartbeat_thread, NULL, NULL, NULL, 5, 0, 0);

void heartbeat_thread(void *a, void *b, void *c) {
    while (1) {
        k_msleep(250);  // scheduler can run other tasks now
        LOG_INF("Heartbeat LED toggling ON...");
        gpio_pin_toggle_dt(&heartbeat_led);
        int64_t current_tick = k_uptime_ticks();
        heartbeat_led_status.time1 = heartbeat_led_status.time2;
        heartbeat_led_status.time2 = k_ticks_to_ns_near64(current_tick);
        heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;

        if(heartbeat_led_event) {
            heartbeat_led_event = 0;
            LOG_INF("Heartbeat LED toggled time = %lld ns", 2*(heartbeat_led_status.time2 - heartbeat_led_status.time1));
        }

        k_msleep(750); // scheduler can run other tasks now
        LOG_INF("Heartbeat LED toggling OFF...");
        gpio_pin_toggle_dt(&heartbeat_led);
        current_tick = k_uptime_ticks();
        heartbeat_led_status.time1 = heartbeat_led_status.time2;
        heartbeat_led_status.time2 = k_ticks_to_ns_near64(current_tick);
        heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;

        if(heartbeat_led_event) {
            heartbeat_led_event = 0;
            LOG_INF("Heartbeat LED toggled time = %lld ns", 2*(heartbeat_led_status.time2 - heartbeat_led_status.time1));
        }
    } 
}


static const struct smf_state machine_states[];

enum machine_state { INIT, DEFAULT_SETUP, AWAKE_RUN, SLEEP, ERROR };

struct s_object {
    /* This must be first */
    struct smf_ctx ctx;
    int last_action_led_toggle_freq ;
    int64_t last_action_led_toggle_time ;
    int sleep_button_pressed ;
    int timer_remaining ;
    // int heartbeat_led_event ;
    int action_led_event ;
    int error;

} s_obj;


// struct s_object {
//     /* This must be first */
//     struct smf_ctx ctx;
//     int last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;
//     int64_t last_action_led_toggle_time = 0;
//     int sleep_button_pressed = 0;
//     int timer_remaining = 0;
//     int heartbeat_led_event = 0;
//     int action_led_event = 0;

// } s_obj;

static void init_run(void *o)
{
    LOG_INF("System Init State");
    // check if interface is ready
    if (!device_is_ready(sleep_button.port)) {
        LOG_ERR("gpio0 interface not ready.");  // logging module output
        return ;  // exit code that will exit main()
    }

    // configure GPIO pin
    s_obj.error = gpio_pin_configure_dt(&sleep_button, GPIO_INPUT);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot configure sw0 pin.");
        return ;
    }
    s_obj.error = gpio_pin_configure_dt(&reset_button, GPIO_INPUT);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot configure reset button.");
        return ;
    }
    s_obj.error = gpio_pin_configure_dt(&freq_up_button, GPIO_INPUT);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot configure frequency up button.");
        return ;
    }
    s_obj.error = gpio_pin_configure_dt(&freq_down_button, GPIO_INPUT);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot configure frequency down button.");
        return ;
    }

    s_obj.error = gpio_pin_configure_dt(&heartbeat_led, GPIO_OUTPUT_ACTIVE);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot configure heartbeat LED.");
        return ;
    }

    s_obj.error = gpio_pin_configure_dt(&iv_pump_led, GPIO_OUTPUT_ACTIVE);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot configure iv pump LED.");
        return ;
    }

    s_obj.error = gpio_pin_configure_dt(&buzzer_led, GPIO_OUTPUT_INACTIVE);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot configure buzzer LED.");
        return ;
    }

    s_obj.error = gpio_pin_configure_dt(&error_led, GPIO_OUTPUT_INACTIVE);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot configure error LED.");
        return ;
    }

    // associate callback with GPIO pin
    // trigger on transition from INACTIVE -> ACTIVE; ACTIVE could be HIGH or LOW
    s_obj.error = gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw0.");
    }
    s_obj.error = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw3.");
    }
    s_obj.error = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw1.");
    }
    s_obj.error = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw2.");
    }
    // populate CB struct with information about the CB function and pin
    gpio_init_callback(&sleep_button_cb, sleep_button_callback, BIT(sleep_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&sleep_button, &sleep_button_cb);

    gpio_init_callback(&reset_button_cb, reset_button_callback, BIT(reset_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&reset_button, &reset_button_cb);

    gpio_init_callback(&freq_up_button_cb, freq_up_button_callback, BIT(freq_up_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&freq_up_button, &freq_up_button_cb);

    gpio_init_callback(&freq_down_button_cb, freq_down_button_callback, BIT(freq_down_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&freq_down_button, &freq_down_button_cb);

    k_event_init(&button_events);

    s_obj.last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;
    s_obj.last_action_led_toggle_time  = 0 ;
    s_obj.sleep_button_pressed =0;
    s_obj.timer_remaining =0;
    // int heartbeat_led_event ;
    s_obj.action_led_event =0;
    s_obj.error = 0;

    iv_pump_led_status.illuminated = 1;
    buzzer_led_status.illuminated = 0;

    gpio_pin_set_dt(&error_led, 0); // ensure error LED is off

    smf_set_state(SMF_CTX(&s_obj), &machine_states[DEFAULT_SETUP]);
    // return SMF_EVENT_HANDLED;

}

static void default_entry(void *o)
{
    LOG_INF("In default setup entry state.");
    // s_obj.error = gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw0.");
    // }
    // s_obj.error = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw3.");
    // }
    // s_obj.error = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw1.");
    // }
    // s_obj.error = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw2.");
    // }
    
    s_obj.last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;
    gpio_pin_set_dt(&iv_pump_led, iv_pump_led_status.illuminated);
    iv_pump_led_status.illuminated = iv_pump_led_status.illuminated;

    gpio_pin_set_dt(&buzzer_led, !iv_pump_led_status.illuminated);
    buzzer_led_status.illuminated = !iv_pump_led_status.illuminated;

    // gpio_pin_set_dt(&error_led, 0); // ensure error LED is off

    k_timer_start(&timer_action, K_MSEC(1000 / (2 * s_obj.last_action_led_toggle_freq)), K_MSEC(1000 / (2 * s_obj.last_action_led_toggle_freq)));

    // gpio_pin_set_dt(&iv_pump_led, 1);
    // iv_pump_led_status.illuminated = 1;

    // gpio_pin_set_dt(&buzzer_led, 0);
    // buzzer_led_status.illuminated = 0;
    // gpio_pin_set_dt(&iv_pump_led, iv_pump_led_status.illuminated);
    // iv_pump_led_status.illuminated = iv_pump_led_status.illuminated;

    // gpio_pin_set_dt(&buzzer_led, !iv_pump_led_status.illuminated);
    // buzzer_led_status.illuminated = !iv_pump_led_status.illuminated;
}

static void default_run(void *o)
{
    LOG_INF("In default setup state.");

    // last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;
    // s_obj.last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;

    gpio_pin_set_dt(&iv_pump_led, iv_pump_led_status.illuminated);
    iv_pump_led_status.illuminated = iv_pump_led_status.illuminated;

    gpio_pin_set_dt(&buzzer_led, !iv_pump_led_status.illuminated);
    buzzer_led_status.illuminated = !iv_pump_led_status.illuminated;

    // gpio_pin_set_dt(&error_led, 0); // ensure error LED is off

    k_timer_start(&timer_action, K_MSEC(1000 / (2 * LED_BLINK_FREQ_HZ)), K_MSEC(1000 / (2 * LED_BLINK_FREQ_HZ)));

    smf_set_state(SMF_CTX(&s_obj), &machine_states[AWAKE_RUN]);
    // return SMF_EVENT_HANDLED;
}

// static void default_exit(void *o)
// {

// }

static void awake_entry(void *o)
{
    LOG_INF("In awake entry state.");
    // enable button interrupts
    // s_obj.error = gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw0.");
    // }
    // s_obj.error = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw3.");
    // }
    // s_obj.error = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw1.");
    // }
    // s_obj.error = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw2.");
    // }

    gpio_pin_set_dt(&iv_pump_led, iv_pump_led_status.illuminated);
    gpio_pin_set_dt(&buzzer_led, buzzer_led_status.illuminated);
    k_timer_start(&timer_action, K_TICKS(s_obj.timer_remaining), K_MSEC(1000 / (2 * s_obj.last_action_led_toggle_freq)));

}

static void awake_run(void *o)
{
    LOG_INF("In awake run state.");
    uint32_t event = k_event_wait(&button_events, 0xF, true, K_FOREVER);

    if(event & SLEEP_BUTTON_EVENT){
        // state = AWAKE_EXIT;
        // next_state = SLEEP;
        smf_set_state(SMF_CTX(&s_obj), &machine_states[SLEEP]);
        return;
    }

    if(event & RESET_BUTTON_EVENT){
        smf_set_state(SMF_CTX(&s_obj), &machine_states[DEFAULT_SETUP]);
        return;
    }

    if(event & FREQ_UP_BUTTON_EVENT) {
        LOG_INF("frequency increase/up button pressed in awake run state."); 
        increase_action_led_blink_frequency();
        if(s_obj.last_action_led_toggle_freq > ACTION_BUTTON_MAX_THRESHOLD_HZ){
            // state = ERROR_ENTRY; // go to error state if frequency is too high
            // gpio_pin_set_dt(&iv_pump_led, 0);
            // gpio_pin_set_dt(&buzzer_led, 0);
            smf_set_state(SMF_CTX(&s_obj), &machine_states[ERROR]);
            return;
            // break;
        } else {                    
            k_timer_start(&timer_action, K_MSEC(1000 / (2 * s_obj.last_action_led_toggle_freq)), K_MSEC(1000 / (2 * s_obj.last_action_led_toggle_freq)));
            // state = AWAKE_ENTRY;
            // smf_set_state(SMF_CTX(&s_obj), &machine_states[AWAKE_RUN]);
        }
    }

    if(event & FREQ_DOWN_BUTTON_EVENT) {
        LOG_INF("frequency decrease/down button pressed in awake run state."); 
        decrease_action_led_blink_frequency();
        if(s_obj.last_action_led_toggle_freq < ACTION_BUTTON_MIN_THRESHOLD_HZ){
            // state = ERROR_ENTRY; // go to error state if frequency is too low
            // gpio_pin_set_dt(&iv_pump_led, 0);
            // gpio_pin_set_dt(&buzzer_led, 0);
            smf_set_state(SMF_CTX(&s_obj), &machine_states[ERROR]);
            return;
        }else {
            k_timer_start(&timer_action, K_MSEC(1000 / (2 * s_obj.last_action_led_toggle_freq)), K_MSEC(1000 / (2 * s_obj.last_action_led_toggle_freq)));
            // state = AWAKE_ENTRY;
            // smf_set_state(SMF_CTX(&s_obj), &machine_states[AWAKE_RUN]);
        }
    }

    // smf_set_state(SMF_CTX(&s_obj), &machine_states[AWAKE_RUN]);
    // return SMF_EVENT_HANDLED;
}

static void awake_exit(void *o)
{
    LOG_INF("In awake exit state.");
    k_timer_stop(&timer_action);
    gpio_pin_set_dt(&iv_pump_led, 0);
    gpio_pin_set_dt(&buzzer_led, 0);

    gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_DISABLE);
    gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_DISABLE);

    // if (next_state == SLEEP) {
    //     LOG_INF("sleep button pressed."); 
    //     state = SLEEP_ENTRY;
    // }

    // if(next_state == DEFAULT_SETUP) {
    //     LOG_INF("reset button pressed."); 
    //     state = DEFAULT_SETUP;
    // }
}

// static void sleep_entry(void *o)
// {
//     // gpio_pin_set_dt(&iv_pump_led, 0);
//     // gpio_pin_set_dt(&buzzer_led, 0);
//     // gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_DISABLE);
// }

static void sleep_run(void *o)
{
    LOG_INF("In sleep run state.");
    s_obj.timer_remaining = k_timer_remaining_get(&timer_action);
    LOG_INF("Timer remaining ticks: %d", s_obj.timer_remaining);
    k_timer_stop(&timer_action);

    uint32_t event = k_event_wait(&button_events, SLEEP_BUTTON_EVENT | RESET_BUTTON_EVENT, true, K_FOREVER);

    if (event & SLEEP_BUTTON_EVENT) {
        LOG_INF("sleep button pressed again, waking up.");
        smf_set_state(SMF_CTX(&s_obj), &machine_states[AWAKE_RUN]);
    } 

    if(event & RESET_BUTTON_EVENT) {
        LOG_INF("reset button pressed in sleep state."); 
        // state = DEFAULT_SETUP;
        smf_set_state(SMF_CTX(&s_obj), &machine_states[DEFAULT_SETUP]);
    } 

    // smf_set_state(SMF_CTX(&s_obj), &machine_states[AWAKE_RUN]);
    // return SMF_EVENT_HANDLED;
}

static void sleep_exit(void *o)
{
    LOG_INF("In sleep exit state.");
    // s_obj.error = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE);
    // if (s_obj.error < 0) {
    //     LOG_ERR("Cannot attach callback to sw3.");
    // }
    s_obj.error = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw1.");
    }

    s_obj.error = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw2.");
    }
}

static void error_entry(void *o)
{
    LOG_INF("In error entry state.");
    gpio_pin_set_dt(&error_led, 1);
    // gpio_pin_set_dt(&iv_pump_led, 0);
    // gpio_pin_set_dt(&buzzer_led, 0);

    gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_DISABLE);
    gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_DISABLE);
    gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_DISABLE);
    gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE);
}

static void error_run(void *o)
{
    LOG_INF("In error run state.");
    s_obj.timer_remaining = k_timer_remaining_get(&timer_action);
    k_timer_stop(&timer_action);

    uint32_t event = k_event_wait(&button_events, RESET_BUTTON_EVENT, true, K_FOREVER);

    if(event & RESET_BUTTON_EVENT) {
        LOG_INF("reset button pressed in error."); 
        // state = DEFAULT_SETUP;
        smf_set_state(SMF_CTX(&s_obj), &machine_states[DEFAULT_SETUP]);
    }

    // smf_set_s tate(SMF_CTX(&s_obj), &machine_states[AWAKE_RUN]);
    // return SMF_EVENT_HANDLED;
}

static void error_exit(void *o)
{
    LOG_INF("In error exit state.");
    gpio_pin_set_dt(&error_led, 0);
    s_obj.error = gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw0.");  
    }
    s_obj.error = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw0.");  
    }
    s_obj.error = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw0.");  
    }
    s_obj.error = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE);
    if (s_obj.error < 0) {
        LOG_ERR("Cannot attach callback to sw0.");  
    }
}

// define states for state machine
static const struct smf_state machine_states[] = {
    [INIT] = SMF_CREATE_STATE(NULL, init_run, NULL, NULL, NULL),
    [DEFAULT_SETUP] = SMF_CREATE_STATE(default_entry, default_run, NULL /*default_exit*/, NULL, NULL),
    [AWAKE_RUN] = SMF_CREATE_STATE(awake_entry, awake_run, awake_exit, NULL, NULL),
    [SLEEP] = SMF_CREATE_STATE(NULL, sleep_run, sleep_exit, NULL, NULL),
    [ERROR] = SMF_CREATE_STATE(error_entry, error_run, error_exit, NULL, NULL),
};

// int state = INIT; // initial state
// int next_state = INIT; // variable to hold the next state

// struct led {
//     int64_t time1;  // int64_t b/c time functions in Zephyr use this type
//     int64_t time2;
//     bool illuminated; // state of the LED (on/off)
// };

// struct led heartbeat_led_status = {
//     .time1 = 0,
//     .time2 = 0,
//     .illuminated = false
// };

// struct led iv_pump_led_status = {
//     .time1 = 0,
//     .time2 = 0,
//     .illuminated = true
// };

// struct led buzzer_led_status = {
//     .time1 = 0,
//     .time2 = 0,
//     .illuminated = false
// };

// struct led error_led_status = {
//     .time1 = 0,
//     .time2 = 0,
//     .illuminated = false
// };

// int last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;
// int64_t last_action_led_toggle_time = 0;
// int sleep_button_pressed = 0;
// int timer_remaining = 0;
// int heartbeat_led_event = 0;
// int action_led_event = 0;

// void heartbeat_thread(void *, void *, void *);

// K_THREAD_DEFINE(heartbeat_thread_id, 1024, heartbeat_thread, NULL, NULL, NULL, 5, 0, 0);

// void heartbeat_thread(void *a, void *b, void *c) {
//     while (1) {
//         k_msleep(250);  // scheduler can run other tasks now
//         gpio_pin_toggle_dt(&heartbeat_led);
//         int64_t current_tick = k_uptime_ticks();
//         heartbeat_led_status.time1 = heartbeat_led_status.time2;
//         heartbeat_led_status.time2 = k_ticks_to_ns_near64(current_tick);
//         heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;

//         if(heartbeat_led_event) {
//             heartbeat_led_event = 0;
//             LOG_INF("Heartbeat LED toggled time = %lld ns", 2*(heartbeat_led_status.time2 - heartbeat_led_status.time1));
//         }

//         k_msleep(750); // scheduler can run other tasks now
//         gpio_pin_toggle_dt(&heartbeat_led);
//         current_tick = k_uptime_ticks();
//         heartbeat_led_status.time1 = heartbeat_led_status.time2;
//         heartbeat_led_status.time2 = k_ticks_to_ns_near64(current_tick);
//         heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;

//         if(heartbeat_led_event) {
//             heartbeat_led_event = 0;
//             LOG_INF("Heartbeat LED toggled time = %lld ns", 2*(heartbeat_led_status.time2 - heartbeat_led_status.time1));
//         }
//     } 
// }

int main (void){
    int32_t ret;
    smf_set_initial(SMF_CTX(&s_obj), &machine_states[INIT]);

    while(1) {
        /* State machine terminates if a non-zero value is returned */
        // ret = smf_run_state(SMF_CTX(&s_obj));
        int events = k_event_wait(&button_events, 0xF, true, K_MSEC(1000));
        ret = smf_run_state(SMF_CTX(&s_obj));

        if (ret) {
            /* handle return code and terminate state machine */
            smf_set_terminate(SMF_CTX(&s_obj), ret);
            break;
        }
        k_msleep(1000);
    }
}

/*
int main(void)
{
    while (1) {
        switch (state) {
            case INIT:
                // check if interface is ready
                if (!device_is_ready(sleep_button.port)) {
                    LOG_ERR("gpio0 interface not ready.");  // logging module output
                    return -1;  // exit code that will exit main()
                }

                // configure GPIO pin
                int err = gpio_pin_configure_dt(&sleep_button, GPIO_INPUT);
                if (err < 0) {
                    LOG_ERR("Cannot configure sw0 pin.");
                    return err;
                }
                err = gpio_pin_configure_dt(&reset_button, GPIO_INPUT);
                if (err < 0) {
                    LOG_ERR("Cannot configure reset button.");
                    return err;
                }
                err = gpio_pin_configure_dt(&freq_up_button, GPIO_INPUT);
                if (err < 0) {
                    LOG_ERR("Cannot configure frequency up button.");
                    return err;
                }
                err = gpio_pin_configure_dt(&freq_down_button, GPIO_INPUT);
                if (err < 0) {
                    LOG_ERR("Cannot configure frequency down button.");
                    return err;
                }

                err = gpio_pin_configure_dt(&heartbeat_led, GPIO_OUTPUT_ACTIVE);
                if (err < 0) {
                    LOG_ERR("Cannot configure heartbeat LED.");
                    return err;
                }

                err = gpio_pin_configure_dt(&iv_pump_led, GPIO_OUTPUT_ACTIVE);
                if (err < 0) {
                    LOG_ERR("Cannot configure iv pump LED.");
                    return err;
                }

                err = gpio_pin_configure_dt(&buzzer_led, GPIO_OUTPUT_INACTIVE);
                if (err < 0) {
                    LOG_ERR("Cannot configure buzzer LED.");
                    return err;
                }

                err = gpio_pin_configure_dt(&error_led, GPIO_OUTPUT_INACTIVE);
                if (err < 0) {
                    LOG_ERR("Cannot configure error LED.");
                    return err;
                }

                // associate callback with GPIO pin
                // trigger on transition from INACTIVE -> ACTIVE; ACTIVE could be HIGH or LOW
                err = gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw0.");
                }
                err = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw3.");
                }
                err = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw1.");
                }
                err = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw2.");
                }
                // populate CB struct with information about the CB function and pin
                gpio_init_callback(&sleep_button_cb, sleep_button_callback, BIT(sleep_button.pin)); // associate callback with GPIO pin
                gpio_add_callback_dt(&sleep_button, &sleep_button_cb);

                gpio_init_callback(&reset_button_cb, reset_button_callback, BIT(reset_button.pin)); // associate callback with GPIO pin
                gpio_add_callback_dt(&reset_button, &reset_button_cb);

                gpio_init_callback(&freq_up_button_cb, freq_up_button_callback, BIT(freq_up_button.pin)); // associate callback with GPIO pin
                gpio_add_callback_dt(&freq_up_button, &freq_up_button_cb);

                gpio_init_callback(&freq_down_button_cb, freq_down_button_callback, BIT(freq_down_button.pin)); // associate callback with GPIO pin
                gpio_add_callback_dt(&freq_down_button, &freq_down_button_cb);

                k_event_init(&button_events);

                state = DEFAULT_SETUP;  // transition to the next state

                break;
            case DEFAULT_SETUP:
                LOG_INF("In default setup state.");
                // enable button interrupts
                err = gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw0.");
                }
                err = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw3.");
                }
                err = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw1.");
                }
                err = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw2.");
                }

                last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;

                gpio_pin_set_dt(&iv_pump_led, 1);
                iv_pump_led_status.illuminated = 1;

                gpio_pin_set_dt(&buzzer_led, 0);
                buzzer_led_status.illuminated = 0;

                gpio_pin_set_dt(&error_led, 0); // ensure error LED is off

                k_timer_start(&timer_action, K_MSEC(1000 / (2 * LED_BLINK_FREQ_HZ)), K_MSEC(1000 / (2 * LED_BLINK_FREQ_HZ)));

                state = AWAKE_ENTRY;

                break;  
            case AWAKE_ENTRY:
                LOG_INF("In awake entry state.");
                // enable button interrupts
                err = gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw0.");
                }
                err = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw3.");
                }
                err = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw1.");
                }
                err = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw2.");
                }

                gpio_pin_set_dt(&iv_pump_led, iv_pump_led_status.illuminated);
                gpio_pin_set_dt(&buzzer_led, buzzer_led_status.illuminated);
                k_timer_start(&timer_action, K_TICKS(timer_remaining), K_MSEC(1000 / (2 * last_action_led_toggle_freq)));

                state = AWAKE_RUN;
                
                break;

            case AWAKE_RUN:
                uint32_t event = k_event_wait(&button_events, 0xF, true, K_FOREVER);

                if(event & SLEEP_BUTTON_EVENT){
                    state = AWAKE_EXIT;
                    next_state = SLEEP;
                }

                if(event & RESET_BUTTON_EVENT){
                    state = AWAKE_EXIT;
                    next_state = DEFAULT_SETUP;
                }

                if(event & FREQ_UP_BUTTON_EVENT) {
                    LOG_INF("frequency increase/up button pressed in awake run state."); 
                    increase_action_led_blink_frequency();
                    if(last_action_led_toggle_freq > ACTION_BUTTON_MAX_THRESHOLD_HZ){
                        state = ERROR_ENTRY; // go to error state if frequency is too high
                    } else {                    
                        k_timer_start(&timer_action, K_MSEC(1000 / (2 * last_action_led_toggle_freq)), K_MSEC(1000 / (2 * last_action_led_toggle_freq)));
                        state = AWAKE_ENTRY;
                    }
                }  

                if(event & FREQ_DOWN_BUTTON_EVENT) {
                    LOG_INF("frequency decrease/down button pressed in awake run state."); 
                    decrease_action_led_blink_frequency();
                    if(last_action_led_toggle_freq < ACTION_BUTTON_MIN_THRESHOLD_HZ){
                        state = ERROR_ENTRY; // go to error state if frequency is too low
                    }else {
                        k_timer_start(&timer_action, K_MSEC(1000 / (2 * last_action_led_toggle_freq)), K_MSEC(1000 / (2 * last_action_led_toggle_freq)));
                        state = AWAKE_ENTRY;
                    }
                }

                break;  // break out of the switch statement without evaluating other cases
            
            case AWAKE_EXIT:
                LOG_INF("In awake exit state.");

                gpio_pin_set_dt(&iv_pump_led, 0);
                gpio_pin_set_dt(&buzzer_led, 0);

                gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_DISABLE);
                gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_DISABLE);

                if (next_state == SLEEP) {
                    LOG_INF("sleep button pressed."); 
                    state = SLEEP_ENTRY;
                }

                if(next_state == DEFAULT_SETUP) {
                    LOG_INF("reset button pressed."); 
                    state = DEFAULT_SETUP;
                }

                break;

            case SLEEP_ENTRY:

                gpio_pin_set_dt(&iv_pump_led, 0);
                gpio_pin_set_dt(&buzzer_led, 0);

                gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_DISABLE);

                state = SLEEP;

                
            case SLEEP:
                LOG_INF("In sleep state.");

                timer_remaining = k_timer_remaining_get(&timer_action);
                LOG_INF("Timer remaining ticks: %d", timer_remaining);
                k_timer_stop(&timer_action);

                event = k_event_wait(&button_events, SLEEP_BUTTON_EVENT | RESET_BUTTON_EVENT, true, K_FOREVER);

                if (event & SLEEP_BUTTON_EVENT) {
                    LOG_INF("sleep button pressed again, waking up.");
                    state = AWAKE_ENTRY;
                } 

                if(event & RESET_BUTTON_EVENT) {
                    LOG_INF("reset button pressed in sleep state."); 
                    state = DEFAULT_SETUP;
                } 

                break;

            case ERROR_ENTRY:
                gpio_pin_set_dt(&error_led, 1);
                gpio_pin_set_dt(&iv_pump_led, 0);
                gpio_pin_set_dt(&buzzer_led, 0);

                gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_DISABLE);
                gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_DISABLE);
                gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_DISABLE);
                gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE);

                state = ERROR;

            case ERROR:
                
                LOG_ERR("In error state!");

                timer_remaining = k_timer_remaining_get(&timer_action);
                k_timer_stop(&timer_action);

                event = k_event_wait(&button_events, RESET_BUTTON_EVENT, true, K_FOREVER);

                if(event & RESET_BUTTON_EVENT) {
                    LOG_INF("reset button pressed in error."); 
                    state = DEFAULT_SETUP;
                }

                break;

            default:
                LOG_ERR("In default state, should not be here!");
                state = ERROR_ENTRY;
                break;
        }

        k_msleep(10);  // include a very short sleep statement to allow any LOG messages to be printed
    }
}
*/

// define callback functions
void sleep_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, SLEEP_BUTTON_EVENT);
    // sleep_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
}

void reset_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, RESET_BUTTON_EVENT);
    // reset_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
}

void freq_up_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, FREQ_UP_BUTTON_EVENT);
    // freq_up_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
}

void freq_down_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, FREQ_DOWN_BUTTON_EVENT);
    // freq_down_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
}



void increase_action_led_blink_frequency(void) {
    // increase the blink frequency of the action LEDs by 1 Hz, up to a max of 5 Hz
    s_obj.last_action_led_toggle_freq += FREQ_UP_INC_HZ;
    LOG_INF("Increased action LED blink frequency");
}

void decrease_action_led_blink_frequency(void) {
    // decrease the blink frequency of the action LEDs by 1 Hz, down to a min of 1 Hz
    s_obj.last_action_led_toggle_freq -= FREQ_DOWN_INC_HZ;
    LOG_INF("Decreased action LED blink frequency");
}


void action_timer_expiry_handler(struct k_timer *timer_action) {
    s_obj.action_led_event = 1;
    gpio_pin_toggle_dt(&iv_pump_led);
    int64_t current_tick2 = k_uptime_ticks();
    iv_pump_led_status.time1 = iv_pump_led_status.time2;
    iv_pump_led_status.time2 = k_ticks_to_ns_near64(current_tick2);
    iv_pump_led_status.illuminated = !iv_pump_led_status.illuminated;

    gpio_pin_toggle_dt(&buzzer_led);
    int64_t current_tick = k_uptime_ticks();
    buzzer_led_status.time1 = buzzer_led_status.time2;
    buzzer_led_status.time2 = k_ticks_to_ns_near64(current_tick);
    buzzer_led_status.illuminated = !buzzer_led_status.illuminated;

    if(s_obj.action_led_event) {
        s_obj.action_led_event = 0;
        LOG_INF("Action LEDs toggled time = %lld ns", 2*(iv_pump_led_status.time2 - iv_pump_led_status.time1));
        LOG_INF("Action LEDs frequency = %d Hz", s_obj.last_action_led_toggle_freq);
    }
}