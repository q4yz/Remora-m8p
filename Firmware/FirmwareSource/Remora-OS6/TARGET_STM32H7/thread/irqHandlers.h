#include "interrupt.h"


void TIM6_IRQHandler()
{
  if(TIM6->SR & TIM_SR_UIF) // if UIF flag is set
  {
    TIM6->SR &= ~TIM_SR_UIF; // clear UIF flag

    Interrupt::TIM6_Wrapper();
  }
}

void TIM7_IRQHandler()
{
  if(TIM7->SR & TIM_SR_UIF) // if UIF flag is set
  {
    TIM7->SR &= ~TIM_SR_UIF; // clear UIF flag

    Interrupt::TIM7_Wrapper();
  }
}

void TIM15_IRQHandler()
{
  if(TIM15->SR & TIM_SR_UIF) // if UIF flag is set
  {
    TIM15->SR &= ~TIM_SR_UIF; // clear UIF flag

    Interrupt::TIM15_Wrapper();
  }
}
