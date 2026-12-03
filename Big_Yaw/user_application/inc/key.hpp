#ifndef KEY_HPP
#define KEY_HPP
#include "main.h"
typedef enum
{
    KEY_PRESSED=0,
    KEY_RELEASED=1,
    KEY_FALLING=2,
    KEY_UPING=3
}key_state_t;
class key
{
private:
GPIO_PinState key_io_stste;
GPIO_PinState last_key_io_state;

    /* data */
public:
    key(GPIO_PinState io_init_state);
   //void Key_State_Reset();
   key_state_t Get_Key_State();
   key_state_t key_state;

};




#endif
