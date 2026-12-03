#include "key.hpp"

key::key(GPIO_PinState io_init_state)
{
    this->key_io_stste=HAL_GPIO_ReadPin(KEY_GPIO_Port,KEY_Pin);
}
key_state_t key::Get_Key_State()
{
    this->key_io_stste=HAL_GPIO_ReadPin(KEY_GPIO_Port,KEY_Pin);
    if(this->key_io_stste==GPIO_PIN_SET && this->last_key_io_state==GPIO_PIN_SET)
    {
        this->key_state=KEY_RELEASED;
    }
    else if(this->key_io_stste==GPIO_PIN_SET && this->last_key_io_state==GPIO_PIN_RESET)
    {
        this->key_state=KEY_UPING;
    }
    else if (this->key_io_stste==GPIO_PIN_RESET && this->last_key_io_state==GPIO_PIN_RESET)
    {
        /* code */
        this->key_state=KEY_UPING;
    }
    else
    {
        this->key_state=KEY_PRESSED;
    }
    this->last_key_io_state-this->key_state;
    this->last_key_io_state=this->key_io_stste;
    return this->key_state;
}
