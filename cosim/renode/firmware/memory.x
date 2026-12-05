/* STM32F746 as Renode's platforms/cpus/stm32f746.repl maps it. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 1024K
  RAM   : ORIGIN = 0x20000000, LENGTH = 320K
}
