#ifndef NEO6M_H
#define NEO6M_H

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define UART_PORT              UART_NUM_1
#define UART_TX_GPIO           GPIO_NUM_27
#define UART_RX_GPIO           GPIO_NUM_26
#define UART_BAUD_RATE         9600

#define UART_GPS_BUFFER_SIZE   128
#define UART_RX_BUFFER_SIZE    1024
#define UART_TX_BUFFER_SIZE    0
#define UART_QUEUE_BUFFER_SIZE 0
#define UART_INTR_ALLOC        0
#define UART_TIMEOUT_MS        100

#define NMEA_MAX_LENGTH     128
#define NMEA_SENTENCE_START '$'
#define NMEA_SENTENCE_END   '\n'
#define NMEA_TYPE_SIZE      5

typedef enum{
    NMEA_UNKNOWN,
    NMEA_GGA,
    NMEA_RMC,
    NMEA_GSA,
    NMEA_GSV,
    NMEA_VTG,
    NMEA_GLL,
    NMEA_ZDA
} nmea_type_t;

typedef struct{
    double   gps_latitude;
    double   gps_longitude;
    float    gps_altitude;
    float    gps_speed_knots;
    uint32_t gps_fix_quality;
    uint32_t gps_satellites;
    bool     gps_valid;
    uint8_t* gps_buffer;
} gps_data_t;

void gps_uart_init(void);
void gps_uart_read(gps_data_t* gps_data);
void gps_uart_parse(gps_data_t* gps_data, uint8_t* sentence_buffer);
void gps_uart_print(gps_data_t* gps_data);

void gps_nmea_parse_gga(gps_data_t* gps_data, uint8_t* sentence_buffer);
void gps_nmea_parse_rmc(gps_data_t* gps_data, uint8_t* sentence_buffer);
void gps_nmea_parse_gsa(gps_data_t* gps_data, uint8_t* sentence_buffer);
void gps_nmea_parse_gsv(gps_data_t* gps_data, uint8_t* sentence_buffer);
void gps_nmea_parse_gll(gps_data_t* gps_data, uint8_t* sentence_buffer);
void gps_nmea_parse_vtg(gps_data_t* gps_data, uint8_t* sentence_buffer);
void gps_nmea_parse_zda(gps_data_t* gps_data, uint8_t* sentence_buffer);

nmea_type_t gps_nmea_type(const uint8_t* sentence_buffer);

#endif