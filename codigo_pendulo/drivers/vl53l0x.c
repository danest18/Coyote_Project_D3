#include "drivers/vl53l0x.h"
#include "config.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

// Register sequence retained from the standalone VL53L0X test.
static bool bus_error, running;
static uint8_t stop_variable;
static volatile bool pending;
static volatile uint64_t irq_time;
static volatile uint32_t irq_count;
static uint64_t last_data, previous_irq;
static vl53l0x_sample_t sample;

static void wr(uint8_t reg, uint8_t value) {
    uint8_t b[]={reg,value};
    if (!bus_error && i2c_write_timeout_us(VL53L0X_I2C,VL53L0X_ADDRESS,b,2,false,VL53L0X_I2C_TIMEOUT_US)!=2) bus_error=true;
}
static bool read_multi(uint8_t reg,uint8_t *b,size_t n) {
    if(bus_error)return false;
    if(i2c_write_timeout_us(VL53L0X_I2C,VL53L0X_ADDRESS,&reg,1,true,VL53L0X_I2C_TIMEOUT_US)!=1 ||
       i2c_read_timeout_us(VL53L0X_I2C,VL53L0X_ADDRESS,b,n,false,VL53L0X_I2C_TIMEOUT_US)!=(int)n) bus_error=true;
    return !bus_error;
}
static uint8_t rd(uint8_t reg){uint8_t v=0;read_multi(reg,&v,1);return v;}
// Blocking only during initialization, with a bounded timeout.
static bool wait_reg(uint8_t reg,uint8_t mask){
    uint64_t start=time_us_64();
    do {uint8_t v=rd(reg);if(bus_error)return false;if(v&mask)return true;sleep_us(200);}
    while(time_us_64()-start<VL53L0X_INIT_TIMEOUT_US);
    return false;
}
static bool spad_info(uint8_t *count,bool *aperture){
    wr(0x80,1);wr(0xFF,1);wr(0x00,0);wr(0xFF,6);wr(0x83,rd(0x83)|4);
    wr(0xFF,7);wr(0x81,1);wr(0x80,1);wr(0x94,0x6B);wr(0x83,0);
    if(!wait_reg(0x83,0xFF))return false;
    wr(0x83,1);uint8_t v=rd(0x92);*count=v&0x7F;*aperture=(v&0x80)!=0;
    wr(0x81,0);wr(0xFF,6);wr(0x83,rd(0x83)&~4);wr(0xFF,1);wr(0x00,1);wr(0xFF,0);wr(0x80,0);
    return !bus_error;
}
static bool calibrate(uint8_t v){wr(0x00,1|v);if(!wait_reg(0x13,7))return false;wr(0x0B,1);wr(0x00,0);return !bus_error;}
static bool configure(void){
    if(rd(0xC0)!=0xEE || bus_error)return false;
    wr(0x89,rd(0x89)|1);wr(0x88,0);wr(0x80,1);wr(0xFF,1);wr(0x00,0);
    stop_variable=rd(0x91);wr(0x00,1);wr(0xFF,0);wr(0x80,0);
    wr(0x60,rd(0x60)|0x12);wr(0x44,0);wr(0x45,0x20);wr(0x01,0xFF);
    uint8_t count,map[6];bool aperture;
    if(!spad_info(&count,&aperture)||!read_multi(0xB0,map,6))return false;
    wr(0xFF,1);wr(0x4F,0);wr(0x4E,0x2C);wr(0xFF,0);wr(0xB6,0xB4);
    uint8_t enabled=0;
    for(unsigned i=0;i<48;i++){
        if(i<(aperture?12u:0u)||enabled==count)map[i/8]&=~(1u<<(i%8));
        else if(map[i/8]&(1u<<(i%8)))enabled++;
    }
    if(enabled!=count || count==0)return false;
    for(unsigned i=0;i<6;i++)wr(0xB0+i,map[i]);
    static const uint8_t tuning[][2]={
        {0xFF,1},{0x00,0},{0xFF,0},{0x09,0},{0x10,0},{0x11,0},{0x24,1},{0x25,0xFF},
        {0x75,0},{0xFF,1},{0x4E,0x2C},{0x48,0},{0x30,0x20},{0xFF,0},{0x30,9},{0x54,0},
        {0x31,4},{0x32,3},{0x40,0x83},{0x46,0x25},{0x60,0},{0x27,0},{0x50,6},{0x51,0},
        {0x52,0x96},{0x56,8},{0x57,0x30},{0x61,0},{0x62,0},{0x64,0},{0x65,0},{0x66,0xA0},
        {0xFF,1},{0x22,0x32},{0x47,0x14},{0x49,0xFF},{0x4A,0},{0xFF,0},{0x7A,0x0A},{0x7B,0},
        {0x78,0x21},{0xFF,1},{0x23,0x34},{0x42,0},{0x44,0xFF},{0x45,0x26},{0x46,5},{0x40,0x40},
        {0x0E,6},{0x20,0x1A},{0x43,0x40},{0xFF,0},{0x34,3},{0x35,0x44},{0xFF,1},{0x31,4},
        {0x4B,9},{0x4C,5},{0x4D,4},{0xFF,0},{0x44,0},{0x45,0x20},{0x47,8},{0x48,0x28},
        {0x67,0},{0x70,4},{0x71,1},{0x72,0xFE},{0x76,0},{0x77,0},{0xFF,1},{0x0D,1},
        {0xFF,0},{0x80,1},{0x01,0xF8},{0xFF,1},{0x8E,1},{0x00,1},{0xFF,0},{0x80,0}
    };
    for(unsigned i=0;i<sizeof tuning/sizeof tuning[0];i++)wr(tuning[i][0],tuning[i][1]);
    wr(0x0A,4);wr(0x84,rd(0x84)&~0x10);wr(0x0B,1);
    wr(0x01,1);if(!calibrate(0x40))return false;
    wr(0x01,2);if(!calibrate(0))return false;
    wr(0x01,0xE8);return !bus_error;
}
static void tof_isr(void){
    if(!(gpio_get_irq_event_mask(VL53L0X_GPIO_INT)&GPIO_IRQ_EDGE_FALL))return;
    gpio_acknowledge_irq(VL53L0X_GPIO_INT,GPIO_IRQ_EDGE_FALL);
    irq_time=time_us_64();++irq_count;pending=true;
}
static void fault(vl53l0x_status_t status){sample.valid=false;sample.status=status;sample.distance_cm=0;sample.distance_mm=0;}
void vl53l0x_init(void){
    sample=(vl53l0x_sample_t){.status=VL53L0X_PENDING};
    running=false;bus_error=false;pending=false;irq_count=0;previous_irq=0;
    i2c_init(VL53L0X_I2C,VL53L0X_I2C_HZ);
    gpio_set_function(VL53L0X_GPIO_SDA,GPIO_FUNC_I2C);gpio_set_function(VL53L0X_GPIO_SCL,GPIO_FUNC_I2C);
    gpio_pull_up(VL53L0X_GPIO_SDA);gpio_pull_up(VL53L0X_GPIO_SCL);
    gpio_init(VL53L0X_GPIO_INT);gpio_set_dir(VL53L0X_GPIO_INT,GPIO_IN);gpio_disable_pulls(VL53L0X_GPIO_INT);
    sleep_ms(10);
    if(!configure()){fault(VL53L0X_INIT_ERROR);return;}
    gpio_add_raw_irq_handler_masked(1u<<VL53L0X_GPIO_INT,tof_isr);
    gpio_acknowledge_irq(VL53L0X_GPIO_INT,GPIO_IRQ_EDGE_FALL);
    gpio_set_irq_enabled(VL53L0X_GPIO_INT,GPIO_IRQ_EDGE_FALL,true);irq_set_enabled(IO_IRQ_BANK0,true);
    wr(0x80,1);wr(0xFF,1);wr(0x00,0);wr(0x91,stop_variable);wr(0x00,1);wr(0xFF,0);wr(0x80,0);wr(0x00,2);
    if(bus_error){fault(VL53L0X_INIT_ERROR);return;}
    last_data=time_us_64();running=true;
}
void vl53l0x_poll(void){
    if(!running)return;
    uint32_t state=save_and_disable_interrupts();
    bool ready=pending;uint64_t stamp=irq_time;uint32_t count=irq_count;pending=false;
    restore_interrupts(state);
    if(!ready){if(time_us_64()-last_data>VL53L0X_DATA_TIMEOUT_US)fault(VL53L0X_TIMEOUT);return;}
    uint8_t data[12];bus_error=false;
    if(!read_multi(0x14,data,sizeof data)){fault(VL53L0X_I2C_ERROR);running=false;return;}
    wr(0x0B,1);
    if(bus_error){fault(VL53L0X_I2C_ERROR);running=false;return;}
    last_data=stamp;sample.timestamp_us=stamp;sample.irq_count=count;++sample.sequence;
    sample.period_us=previous_irq?(uint32_t)(stamp-previous_irq):0;previous_irq=stamp;
    sample.range_status=(data[0]&0x78)>>3;
    uint16_t mm=((uint16_t)data[10]<<8)|data[11];
    if(sample.range_status!=11 || mm<VL53L0X_MIN_MM || mm>VL53L0X_MAX_MM){fault(VL53L0X_RANGE);return;}
    sample.distance_mm=mm;sample.distance_cm=mm/10.0f;sample.valid=true;sample.status=VL53L0X_OK;
}
vl53l0x_sample_t vl53l0x_get_sample(void){return sample;}
