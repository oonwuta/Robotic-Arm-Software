#include "./../../Hiwonder.hpp"
#include <Arduino.h>

#define BUZZER_TASK_PERIOD  ((float)30) /* Buzzer status refresh interval (ms) */

//buzzer function to use just call blink with on and off cycle. something about long beeps but i didnt get that far

static void buzzer_control_callback(Buzzer_t* obj)
{
  /* Try to get new control data from the queue. If it is successfully retrieved, reset the state machine and restart a control loop. */
    if(obj->new_flag != 0) { //initalizing buzzer control
        obj->new_flag = 0;
        obj->stage = BUZZER_STAGE_START_NEW_CYCLE;
    }
    /* State machine processing */
    switch(obj->stage) {
        case BUZZER_STAGE_START_NEW_CYCLE: {
            if(obj->ticks_on > 0 && obj->freq > 0) {
                ledcWriteTone(obj->buzzer_channel , obj->freq); /* sound buzzer */
                if(obj->ticks_off > 0) {/* If the mute time is not 0, it means a beep, otherwise it means a long beep. */
                    obj->ticks_count = 0;
                    obj->stage = BUZZER_STAGE_WATTING_OFF; /* Wait until the chime time is over */
                }else{
					obj->stage = BUZZER_STAGE_IDLE; /* Long beep, turn to idle */
				}
            } else { /* As long as the ringing time is 0, it is silent */
                ledcWriteTone(obj->buzzer_channel , 0);
				obj->stage = BUZZER_STAGE_IDLE;  /* Long mute, transition to idle */
            }
            break;
        }
        case BUZZER_STAGE_WATTING_OFF: {
            obj->ticks_count += BUZZER_TASK_PERIOD;
            if(obj->ticks_count >= obj->ticks_on) { /* Ringing time ends */
                ledcWriteTone(obj->buzzer_channel , 0);
                obj->stage = BUZZER_STAGE_WATTING_PERIOD_END;
            }
            break;
        }
        case BUZZER_STAGE_WATTING_PERIOD_END: { /* Wait for the cycle to end */
            obj->ticks_count += BUZZER_TASK_PERIOD;
            if(obj->ticks_count >= (obj->ticks_off + obj->ticks_on)) {
                obj->ticks_count -= (obj->ticks_off + obj->ticks_on);
                if(obj->repeat == 1) { /* This control task can be ended when the remaining number of repetitions is 1. */
                    ledcWriteTone(obj->buzzer_channel , 0);
                    obj->stage = BUZZER_STAGE_IDLE;
                } else {
                    ledcWriteTone(obj->buzzer_channel , obj->freq);
                    obj->repeat = obj->repeat == 0 ? 0 : obj->repeat - 1;
                    obj->stage = BUZZER_STAGE_WATTING_OFF;
                }
            }
            break;
        }
        case BUZZER_STAGE_IDLE: {
            break;
        }
        default:
            break;
    }
}


void Buzzer_t::init(uint8_t pin , uint8_t channel , uint16_t frequency)
{
    buzzer_pin = pin; //spesific pin number
    stage = BUZZER_STAGE_IDLE; //state machine flag
    ticks_count = 0; //counting variable to count buzzer
    freq = frequency; //freuency of incrementation
    buzzer_channel = channel; //spesific pin for buzzer. Sets spesific ledc pin to spesific frequency
    ledcSetup(buzzer_channel,frequency,12); //setup ledc object pwm channel, pwm frequency, pwm resolution
    ledcAttachPin(buzzer_pin, buzzer_channel); //attach pin (initialize that jawn) pwm output, pwm channel
    ledcWrite(buzzer_channel, 2048); //sets duty cycle for ledc pin pin, cycle
    ledcWriteTone(buzzer_channel , 0); //setup ledc pin to 50% pwm tone for spesific frequency pin, frequency
    timer_buzzer.attach((BUZZER_TASK_PERIOD/1000), buzzer_control_callback , this); //timer_buzzer is a ticker object which is just a repeatedlyc alled function OVER SOME INTERVAL (TASKPERIOD/100) and the functino is the one described and its referencing itdelf as the ticker object to be passsed through 
}

void Buzzer_t::on_off(uint8_t state)
{
  if(state != 0)
  {
    blink(1500 , 200 , 400 , 0);
  }else{
    blink(1500 , 0 , 400 , 0);
  }
}

void Buzzer_t::blink(uint16_t frequency , uint16_t on_time , uint16_t off_time , uint16_t count)
{ //code starts with blink once blink is set you intiialize your on time off time and count which signals to the above funcitont that it should reset the state
    new_flag = 1;
    freq = frequency;
    ticks_on = on_time;
    ticks_off = off_time;
    repeat = count;
}
