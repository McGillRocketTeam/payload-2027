#include "sensors/drivers/tmp102/tmp102.h"

int tmp102_read_raw(const tmp102_ctx_t *ctx, uint16_t *raw)
{
    // read into raw using i2c_read function inside ctx
    int ret = ctx->i2c_read(ctx->handle, ctx->addr, 
                            TMP102_TEMP_REG,
                            (uint8_t *)raw, // typecast raw to match i2c_read signature
                            sizeof(*raw)); 
                            
    // ERROR HANDLING: check if the read was successful, return if not
    if (ret != 0) {
          return ret;
    }

    // shift raw right by 4 bits to get 12-bit temperature value
    * raw = (*raw) >> 4; // EM mode = 0, if EM mode = 1, shift by 3 bits instead
    
    // return read status (0)
    return ret;
}

float tmp102_raw_to_celsius(uint16_t raw)
{
    // set up variable to hold temperature value
    float temp;

    // check if leftmost bit 0/1
    if (raw & 0x800) {
        // generate two's complement
        raw = ~raw + 1;
        // convert to decimal number, multiply by resolution, and negate
        temp = (float)raw * 0.0625 * -1;
    }
    else {
        // convert to decimal number, multiply by resolution
        temp = (float)raw * 0.0625;
    }

    // return value
    return temp;
}
