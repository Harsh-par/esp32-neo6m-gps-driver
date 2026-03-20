#include "neo6m_ublox.h"

uint8_t gps_buffer[UART_GPS_BUFFER_SIZE];

gps_data_t gps_data = 
{
    .gps_buffer = gps_buffer
};

void app_main()
{
    // initializes the esp32 uart for the gps
    gps_uart_init();

    while(true)
    {
        // reads the gps and updates the gps data
        // then if data is valid then print to serial
        gps_uart_read(&gps_data);
        
        if(gps_data.gps_valid)
        {
            gps_uart_print(&gps_data);
        }
    }
}