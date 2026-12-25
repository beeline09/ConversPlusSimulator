/*
 * main_glue.c — the firmware's main.c with the virtual adapter attached. Compiled once with
 * -DFIRMWARE_MAIN="<tree>/Core/Src/main.c": everything main.c declares at file level is in scope
 * here, so the two verbatim pieces of it (cut out by adapter.py) are included where the stand needs them.
 * The firmware's own main() is never called: the peripherals are not initialised, the stand runs the
 * pieces of main() that are the firmware's own code.
 */
#include "stm32f4xx_hal.h"
#include "hal_live.h"

#include FIRMWARE_MAIN

/* What main() does once the peripherals are up, USER CODE Init and USER CODE 2 of main.c */
void simSetup(void) {
#include "main_init_user.inc"
	simAttach(&hcan1, &hcan2, &huart1, &huart2);
#include "main_init.inc"
}

/* One turn of the endless loop, USER CODE 3 of main.c; it ends with __WFI() */
void simLoopBody(void) {
#include "main_loop.inc"
}
