#ifndef INTEGRATION_CFG_H
#define INTEGRATION_CFG_H
#define BLUETOOTH_BAUD 9600u
#define SENSOR_PERIOD_MS 50u
#define SENSOR_RETRY_MS 2000u
#define TELEMETRY_PERIOD_MS 250u
/* Legacy one-shot motor tests are disabled in the propeller-equipped PID build. */
/* Receiver never starts a motor. */
/* USART6 PC6/PC7 is exclusively owned by MTF-02P. */
#define ENABLE_USART6 1u
#define MTF02_POLL_MS 5u
#define OLED_PERIOD_MS 500u
#define OLED_RETRY_MS 2000u
#endif
