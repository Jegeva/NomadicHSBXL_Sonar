#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/usart.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/systick.h>
#include <libopencm3/stm32/timer.h>
#include <libopencm3/stm32/exti.h>
#include "projspeeds.h"
#include "freqs.h"
#include "libLHP_UART.h"

#define U16MAX 0xffff

volatile uint32_t curr_freq_rnk=00;

// wraps around every 12h
volatile uint32_t system_millis;
void sys_tick_handler(void)
{  
  system_millis+=5;	
  if((system_millis % 10) == 0){
    curr_freq_rnk++;
    if(curr_freq_rnk>(FRQS_SIZE-1)){
      curr_freq_rnk=0;    //TIM2_CNT=1;
    }
    if(freqs[curr_freq_rnk]>10   )
    timer_set_oc_value(TIM2, TIM_OC1,(freqs[curr_freq_rnk]));
  }
}



const struct rcc_clock_scale * curr_clockscale;
void clock_setup(){
  /* this is within the spec */
  /* this is overclocking the pll beyond the chip specs */
  // curr_clockscale = & turbodontdothis;
  rcc_clock_setup_pll(rccp);
}

void systick_setup(){
  systick_set_reload( curr_clockscale->ahb_frequency / 200 ); //5ms
  systick_set_clocksource(STK_CSR_CLKSOURCE_AHB);
  systick_counter_enable();
  systick_interrupt_enable();
}


void gpio_setup(){
  rcc_periph_clock_enable(RCC_GPIOC);
  rcc_periph_clock_enable(RCC_GPIOB);
  rcc_periph_clock_enable(RCC_GPIOA);
  rcc_periph_clock_enable(RCC_AFIO); // for extis
  
  gpio_set_mode 	(
			 GPIOC,
			 GPIO_MODE_OUTPUT_2_MHZ,
			 GPIO_CNF_OUTPUT_PUSHPULL,
			 GPIO13);

  // B 12,13,14,15 ->
  // output for the mux that commands the Adresses of the
  // active transducer : 0 to 15
  // 4 high bits of GPI0B_ODR = address
  gpio_set_mode 	(
			 GPIOB,
			 GPIO_MODE_OUTPUT_2_MHZ,
			 GPIO_CNF_OUTPUT_PUSHPULL,
			 GPIO12|GPIO13|GPIO14|GPIO15
			 );

  // to the TL815 > portA
  // GPIO11 > BINH   : Out
  // GPIO10 > BLNKO  : Out
  // GPIO9  > ECHO   : In
  // GPIO8  > INIT   : Out

#define GPIO_BINH  GPIO11
#define GPIO_BLNK GPIO10
#define GPIO_ECHO GPIO9
#define GPIO_INIT GPIO8
  
  gpio_set_mode 	(
			 GPIOA,
			 GPIO_MODE_OUTPUT_50_MHZ,
			 GPIO_CNF_OUTPUT_PUSHPULL,
			 GPIO_BINH|GPIO_BLNK|GPIO_INIT
			 );
  gpio_set_mode 	(
			 GPIOA,
			 GPIO_MODE_INPUT,
			 GPIO_CNF_INPUT_FLOAT,
			 GPIO_ECHO
			 );
  nvic_enable_irq(NVIC_EXTI9_5_IRQ);
   //  nvic_enable_irq(NVIC_EXTI0_IRQ);
  exti_select_source(EXTI9, GPIOA);
  exti_set_trigger(EXTI9, EXTI_TRIGGER_RISING);
  exti_enable_request(EXTI9);
 
}
  
  



void tim_setup(){

  /*
    340m = 1s
    0.2m = x
    x = 0.2 / 340 = 0.000588235294118
    1.7 kHz
    72MHz / 1.7 kHz = 42352 < 65535 so no need to chain timers
   */
  // APB1 > 36MHZ > /2 for timers 18MHz
  rcc_periph_clock_enable(RCC_TIM2);
  nvic_enable_irq(NVIC_TIM2_IRQ);
  rcc_periph_reset_pulse(RST_TIM2);
  // counts from 0 to ARR then overflow and restarts at 0 
  timer_set_mode(TIM2, TIM_CR1_CKD_CK_INT, TIM_CR1_CMS_EDGE, TIM_CR1_DIR_UP);
  // of in oc output frozen
  // timer_set_oc_mode(TIM2, TIM_OC1,TIM_OCM_FROZEN );
  // oc value, fires an interrupt then
  timer_enable_oc_output(TIM2, TIM_OC1);
  timer_set_oc_value(TIM2, TIM_OC1,10);
  // overflow = full scale of the 16 bits
  timer_set_period(TIM2, 0xffff);
  //timer_update_on_overflow(TIM2);
  timer_enable_update_event(TIM2);
  //timer_disable_preload(TIM2);
  timer_continuous_mode(TIM2);
  // timer apb1
  //timer_set_prescaler(TIM2,  10);
  TIM2_PSC = 42351;
  // force loading of all buffered registers
  TIM2_EGR |= TIM_EGR_UG;
  
  timer_enable_counter(TIM2);
  //timer_enable_irq(TIM2,TIM_DIER_CC1IE|TIM_DIER_UIE);
  timer_enable_irq(TIM2,TIM_DIER_UIE);
}



#define SONAR_TRANSDCR_NR 16

volatile uint16_t distances[SONAR_TRANSDCR_NR];

volatile unsigned int currSonarID;
volatile unsigned char waitingEcho;
volatile unsigned int measureSonar;
int readSonar(unsigned int sonarID){
  unsigned int d;
  currSonarID = sonarID;
  // send the sonar adress on the 4515
  GPIOB_ODR = (sonarID <<12) & 0xff00;
  //reset the timer counter
  TIM2_CNT = 0;
  // start emitting
  // just in case
  exti_disable_request(EXTI9);
  exti_reset_request(EXTI9);

  // GPIOA_BSRR =  (GPIO_BLNK | GPIO_BINH)<< 16 ; // unset BLNK
  //GPIOA_ODR&=~GPIO_BINH; // enable internal blanking
  // GPIOA_BSRR =  (GPIO_BINH << 16) ; // unset BINH > enable internal blanking
  
  //GPIOA_ODR |= GPIO_INIT | GPIO_BLNK; // start + blank...;
  GPIOA_BSRR =  GPIO_BINH | GPIO_BLNK;
  GPIOA_BSRR = GPIO_INIT;// | GPIO_BLNK | GPIO_BINH; // start + blank...;
  
  while(TIM2_CNT < 5); // wait 2.3ms

  //GPIOA_ODR &=~ GPIO_BLNK; // ... then stop blank


  GPIOA_BSRR =  GPIO_BLNK << 16;
  // while( (TIM2_CNT < 200)){ for mult targs
    waitingEcho =1;
    measureSonar = 0;
    exti_enable_request(EXTI9);
    while (waitingEcho && (TIM2_CNT < 200)); // waiting until we get an echo or distance  < 20m (TIM2 is in units of 0.1m)
    if(! waitingEcho){
      distances[currSonarID] = measureSonar;
      GPIOA_BSRR = GPIO_BLNK;//blank //GPIOA_ODR|=GPIO_BLNK; // blank...
      while(TIM2_CNT<(measureSonar+3)); // ... for 0.6ms (min 0.44ms)...
      GPIOA_BSRR = GPIO_BLNK<<16; // ... then stop blank
    }else{
      distances[currSonarID] = 0;
    }
    //}
    GPIOA_BSRR = GPIO_INIT <<16;

  exti_disable_request(EXTI9);
  while(TIM2_CNT < (measureSonar+140)); // stand down 80ms
}

int main(){  
  clock_setup();
  gpio_setup();
  setup_UART2();
  GPIOC_ODR=GPIO13;
  clrscreen_uart(USART1);
  printstr(USART2,"Nomadic HSBXL Sonar\r\n"__FILE__ "\r\n"  __DATE__ " - " __TIME__ "\r\n");
  //systick_setup();
  tim_setup();
  uint32_t start = system_millis;
  unsigned int j = 0;

 
  //  GPIOB_ODR = 0xf000;//((15) << 8);

  while(1){
    //GPIOC_ODR ^= GPIO13;
    //    j=4;
    readSonar(j);
    j = (j+1)%16;
    
    if(j==0){
      //send measurements over UART
      //printstr_blocking(USART2,"a\r\n");
      printraw_blocking(USART2,(char*)&distances,sizeof(uint16_t)*SONAR_TRANSDCR_NR);
      printstr(USART2,"\r\n");
      for(unsigned int i=0;i<30000;i++){
	asm("NOP");
      }
      
    }
  };

}


void tim2_isr(void)
{
  

  if (TIM2_SR &  TIM_SR_CC1IF) {
    TIM2_SR&=~(TIM_SR_CC1IF);
    
    TIM2_CNT = 0;
    // GPIOC_ODR ^= GPIO13;
  }
  
  if (TIM2_SR &  TIM_SR_UIF) {
    TIM2_SR&=~(TIM_SR_UIF);
    
    GPIOC_ODR ^= GPIO13;
   
  }
  
  //  TIM2_SR=0;
}

void exti9_5_isr(void){

  exti_disable_request(EXTI9);
  exti_reset_request(EXTI9);
  // exti fired on echo
  measureSonar = TIM2_CNT;
  waitingEcho=0;
  //GPIOC_ODR ^= GPIO13;  
  




}
