#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h> 
#include <zephyr/logging/log.h>  // needs CONFIG_LOG=y in your prj.conf
// #include <zephyr/drivers/adc.h> // CONFIG_ADC=y
// #include <zephyr/drivers/pwm.h> // CONFIG_PWM=y
// #include <zephyr/smf.h> // CONFIG_SMF=y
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

#define SLEEP_BUTTON_EVENT BIT(0)
#define FREQ_UP_BUTTON_EVENT BIT(1)
#define FREQ_DOWN_BUTTON_EVENT BIT(2)
#define RESET_BUTTON_EVENT BIT(3)

K_EVENT_DEFINE(button_events);


//timer functions
// void heartbeat_timer_expiry_handler(struct k_timer *timer_heartbeat);

void action_timer_expiry_handler(struct k_timer *timer_action);

// K_TIMER_DEFINE(timer_heartbeat, heartbeat_timer_expiry_handler, NULL); //not sure if null or heartbeat_timer_stop_handler
K_TIMER_DEFINE(timer_action, action_timer_expiry_handler, NULL); //not sure if null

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

// bool sleep_button_event = 0;  // flag to indicate that the sleep button has been pressed
// bool reset_button_event = 0;  // flag to indicate that the reset button has been pressed
// bool freq_up_button_event = 0;  // flag to indicate that the reset button has been pressed
// bool freq_down_button_event = 0;  // flag to indicate that the reset button has been pressed

// define callback functions
void sleep_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void reset_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void freq_up_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void freq_down_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);

// initialize GPIO Callback Structs
static struct gpio_callback sleep_button_cb;  // example; need one per callback (button)  
static struct gpio_callback reset_button_cb;  // example; need one per callback (button)  
static struct gpio_callback freq_up_button_cb;  // example; need one per callback (button)  
static struct gpio_callback freq_down_button_cb;  // example; need one per callback (button

// define states for state machine (THESE ARE ONLY PLACEHOLDERS)
enum states { INIT, DEFAULT_SETUP, AWAKE_ENTRY, AWAKE_RUN, AWAKE_EXIT, SLEEP_ENTRY, SLEEP, ERROR_ENTRY, ERROR};
int state = INIT; // initial state
int next_state = INIT; // variable to hold the next state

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

// placeholder variables
// int condition_to_leave_awake_state = 0;
// int next_state = SLEEP;

int last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;
int64_t last_action_led_toggle_time = 0;
int sleep_button_pressed = 0;
int timer_remaining = 0;
int heartbeat_led_event = 0;
int action_led_event = 0;

void heartbeat_thread(void *, void *, void *);

K_THREAD_DEFINE(heartbeat_thread_id, 1024, heartbeat_thread, NULL, NULL, NULL, 5, 0, 0);

void heartbeat_thread(void *a, void *b, void *c) {
    while (1) {
        k_msleep(250);  // scheduler can run other tasks now
        gpio_pin_toggle_dt(&heartbeat_led);
        int64_t current_tick = k_uptime_ticks();
        heartbeat_led_status.time1 = heartbeat_led_status.time2;
        heartbeat_led_status.time2 = k_ticks_to_ns_near64(current_tick);
        heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;

        if(heartbeat_led_event) {
            heartbeat_led_event = 0;
            LOG_INF("Heartbeat LED toggled time = %lld ns", 2*(heartbeat_led_status.time2 - heartbeat_led_status.time1));
            // gpio_pin_toggle_dt(&heartbeat_led);
            // heartbeat_led_status.toggle_time = k_uptime_get();
        }

        k_msleep(750); // scheduler can run other tasks now
        gpio_pin_toggle_dt(&heartbeat_led);
        current_tick = k_uptime_ticks();
        heartbeat_led_status.time1 = heartbeat_led_status.time2;
        heartbeat_led_status.time2 = k_ticks_to_ns_near64(current_tick);
        heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;

        if(heartbeat_led_event) {
            heartbeat_led_event = 0;
            LOG_INF("Heartbeat LED toggled time = %lld ns", 2*(heartbeat_led_status.time2 - heartbeat_led_status.time1));
            // gpio_pin_toggle_dt(&heartbeat_led);
            // heartbeat_led_status.toggle_time = k_uptime_get();
        }
    } 
}

int main(void)
{
    while (1) {
    
        // int64_t current_time = k_uptime_get();  // get the current time in milliseconds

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

                // k_timer_start(&timer_heartbeat, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS));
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

                // uint32_t event = k_event_wait(&button_events, 0xF, true, K_FOREVER);

                // if(event & RESET_BUTTON_EVENT) {
                //     LOG_INF("reset button pressed in awake entry."); 
                //     last_action_led_toggle_freq = LED_BLINK_FREQ_HZ;
                //     state = DEFAULT_SETUP;
                //     // reset_button_event = 0;  // clear the event after taking action

                // }

                state = AWAKE_RUN;
                
                break;

            case AWAKE_RUN:
                // LOG_INF("In awake run state.");
                
                // gpio_pin_set_dt(&iv_pump_led, iv_pump_led_status.illuminated);
                // gpio_pin_set_dt(&buzzer_led, buzzer_led_status.illuminated);

                uint32_t event = k_event_wait(&button_events, 0xF, true, K_FOREVER);
                // uint32_t event_r = k_event_wait(&button_events, RESET_BUTTON_EVENT, true, K_FOREVER);
                // uint32_t event_fup = k_event_wait(&button_events, FREQ_UP_BUTTON_EVENT, true, K_FOREVER);
                // uint32_t event_fdown = k_event_wait(&button_events, FREQ_DOWN_BUTTON_EVENT, true, K_FOREVER);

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
                    // freq_up_button_event = 0;  // clear the event after taking action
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
                    // freq_down_button_event = 0;  // clear the event after taking action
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
                    // next_state = SLEEP_ENTRY; // reset next_state
                    // sleep_button_event = 0;  // clear the event after taking action
                }

                if(next_state == DEFAULT_SETUP) {
                    LOG_INF("reset button pressed."); 
                    state = DEFAULT_SETUP;
                    // reset_button_event = 0;  // clear the event after taking action
                }

                break;

            case SLEEP_ENTRY:

                gpio_pin_set_dt(&iv_pump_led, 0);
                gpio_pin_set_dt(&buzzer_led, 0);

                gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_DISABLE);

                state = SLEEP;

                
            case SLEEP:
                LOG_INF("In sleep state.");
                // gpio_pin_set_dt(&iv_pump_led, 0);
                // gpio_pin_set_dt(&buzzer_led, 0);

                // gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_DISABLE);

                timer_remaining = k_timer_remaining_get(&timer_action);
                LOG_INF("Timer remaining ticks: %d", timer_remaining);
                k_timer_stop(&timer_action);
                // LOG_INF("In sleep state, action LEDs off.");

                event = k_event_wait(&button_events, SLEEP_BUTTON_EVENT | RESET_BUTTON_EVENT, true, K_FOREVER);

                if (event & SLEEP_BUTTON_EVENT) {
                    LOG_INF("sleep button pressed again, waking up.");
                    state = AWAKE_ENTRY;

                    // gpio_pin_set_dt(&iv_pump_led, iv_pump_led_status.illuminated);
                    // gpio_pin_set_dt(&buzzer_led, buzzer_led_status.illuminated);

                    // k_timer_start(&timer_action, K_TICKS(timer_remaining), K_MSEC(1000 / (2 * last_action_led_toggle_freq)));
                    // LOG_INF("sleep button pressed."); 
                    // sleep_button_event = 0;  // clear the event after taking action
                    state = AWAKE_ENTRY;
                } 

                if(event & RESET_BUTTON_EVENT) {
                    LOG_INF("reset button pressed in sleep state."); 
                    state = DEFAULT_SETUP;
                    // reset_button_event = 0;  // clear the event after taking action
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
                // LOG_INF("Timer remaining ticks: %d", timer_remaining);
                k_timer_stop(&timer_action);

                // gpio_pin_set_dt(&error_led, 1);
                // gpio_pin_set_dt(&iv_pump_led, 0);
                // gpio_pin_set_dt(&buzzer_led, 0);

                // gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_DISABLE);
                // gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_DISABLE);
                // gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_DISABLE);
                // gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE);

                event = k_event_wait(&button_events, RESET_BUTTON_EVENT, true, K_FOREVER);

                if(event & RESET_BUTTON_EVENT) {
                    LOG_INF("reset button pressed in error."); 
                    state = DEFAULT_SETUP;
                    // reset_button_event = 0;  // clear the event after taking action
                }

                break;

            default:
                LOG_ERR("In default state, should not be here!");
                state = ERROR_ENTRY;
                break;
        }

        // if(heartbeat_led_event) {
        //     heartbeat_led_event = 0;
        //     LOG_INF("Heartbeat LED toggled time = %lld ns", 2*(heartbeat_led_status.time2 - heartbeat_led_status.time1));
        //     // gpio_pin_toggle_dt(&heartbeat_led);
        //     // heartbeat_led_status.toggle_time = k_uptime_get();
        // }

        // if(action_led_event) {
        //     action_led_event = 0;
        //     LOG_INF("Action LEDs toggled time = %lld ns", 2*(iv_pump_led_status.time2 - iv_pump_led_status.time1));
        //     LOG_INF("Action LEDs frequency = %d Hz", last_action_led_toggle_freq);
        // }

        k_msleep(10);  // include a very short sleep statement to allow any LOG messages to be printed
    }
}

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
    last_action_led_toggle_freq += FREQ_UP_INC_HZ;
    LOG_INF("Increased action LED blink frequency");
}

void decrease_action_led_blink_frequency(void) {
    // decrease the blink frequency of the action LEDs by 1 Hz, down to a min of 1 Hz
    last_action_led_toggle_freq -= FREQ_DOWN_INC_HZ;
    LOG_INF("Decreased action LED blink frequency");
}

// void heartbeat_timer_expiry_handler(struct k_timer *timer_heartbeat) {
//     // This function is called when the heartbeat timer expires
//     // You can add code here to handle the timer expiry event
//     LOG_INF("Heartbeat timer expired");
//     gpio_pin_toggle_dt(&heartbeat_led);
//     int64_t current_tick = k_uptime_ticks();
//     heartbeat_led_status.time1 = heartbeat_led_status.time2;
//     heartbeat_led_status.time2 = k_ticks_to_ns_near64(current_tick);
//     heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;
//     heartbeat_led_event = 1;
// }


void action_timer_expiry_handler(struct k_timer *timer_action) {
    // This function is called when the action timer expires
    // You can add code here to handle the timer expiry event
    // LOG_INF("Action timer expired");
    action_led_event = 1;
    gpio_pin_toggle_dt(&iv_pump_led);
    // int64_t current_tick2 = k_uptime_get();
    // iv_pump_led_status.time1 = iv_pump_led_status.time2;
    // iv_pump_led_status.time2 = current_tick2;
    int64_t current_tick2 = k_uptime_ticks();
    iv_pump_led_status.time1 = iv_pump_led_status.time2;
    iv_pump_led_status.time2 = k_ticks_to_ns_near64(current_tick2);
    iv_pump_led_status.illuminated = !iv_pump_led_status.illuminated;

    gpio_pin_toggle_dt(&buzzer_led);
    int64_t current_tick = k_uptime_ticks();
    buzzer_led_status.time1 = buzzer_led_status.time2;
    buzzer_led_status.time2 = k_ticks_to_ns_near64(current_tick);
    buzzer_led_status.illuminated = !buzzer_led_status.illuminated;

    if(action_led_event) {
        action_led_event = 0;
        LOG_INF("Action LEDs toggled time = %lld ns", 2*(iv_pump_led_status.time2 - iv_pump_led_status.time1));
        LOG_INF("Action LEDs frequency = %d Hz", last_action_led_toggle_freq);
    }
}


// methods
// data