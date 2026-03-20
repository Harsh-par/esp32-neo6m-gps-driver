#include "neo6m_ublox.h"

/*
note this driver is still work in progress
*/

void gps_uart_init(void)
{
    uart_config_t uart_configuration = {
        .baud_rate  = UART_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    uart_driver_install(UART_PORT, UART_RX_BUFFER_SIZE, UART_TX_BUFFER_SIZE, UART_QUEUE_BUFFER_SIZE, NULL, UART_INTR_ALLOC);
    uart_param_config(UART_PORT, &uart_configuration);

    uart_set_pin(UART_PORT, UART_TX_GPIO, UART_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void gps_uart_read(gps_data_t* gps_data)
{
    static uint8_t ring_buffer[UART_GPS_BUFFER_SIZE];
    static uint8_t ring_buffer_index;

    int length_bytes = uart_read_bytes(UART_PORT, gps_data->gps_buffer, UART_GPS_BUFFER_SIZE, UART_TIMEOUT_MS);

    if(length_bytes <= 0) return;

    for (int i = 0; i < length_bytes; i++)
    {
        uint8_t current_character = gps_data->gps_buffer[i];

        switch(current_character)
        {
            case NMEA_SENTENCE_START : 
                ring_buffer_index = 0;               
                ring_buffer[ring_buffer_index] = current_character;
                ring_buffer_index++;
                break;
            case NMEA_SENTENCE_END :
                ring_buffer[ring_buffer_index] = '\0';
                ring_buffer_index = 0;   
                gps_uart_parse(gps_data, ring_buffer);
                printf("\n%s\n", ring_buffer);
                break;
            default :
                if(ring_buffer_index < sizeof(ring_buffer) - 1)
                {
                    ring_buffer[ring_buffer_index] = current_character;
                    ring_buffer_index++;
                }
                else ring_buffer_index = 0;
        }
    }
}

void gps_uart_parse(gps_data_t* gps_data, uint8_t* sentence_buffer)
{
    switch(gps_nmea_type(sentence_buffer))
    {
        case NMEA_GGA :
            gps_nmea_parse_gga(gps_data, sentence_buffer);
            break;
        case NMEA_RMC :
            gps_nmea_parse_rmc(gps_data, sentence_buffer);
            break;
        case NMEA_GSA :
            gps_nmea_parse_gsa(gps_data, sentence_buffer);
            break;
        case NMEA_GSV :
            gps_nmea_parse_gsv(gps_data, sentence_buffer);
            break;
        case NMEA_VTG :
            gps_nmea_parse_vtg(gps_data, sentence_buffer);
            break;
        case NMEA_GLL :
            gps_nmea_parse_gll(gps_data, sentence_buffer);
            break;
        case NMEA_ZDA :
            gps_nmea_parse_zda(gps_data, sentence_buffer);
            break;
        default : 
            break;    
    }
}

void gps_uart_print(gps_data_t* gps_data)
{
    printf("\nLat : %lf Long : %lf", gps_data->gps_latitude, gps_data->gps_longitude);
}

nmea_type_t gps_nmea_type(const uint8_t* sentence_buffer)
{
    if(strlen((const char*)sentence_buffer) < 6)
        return NMEA_UNKNOWN;

    if(sentence_buffer[3] == 'G' && sentence_buffer[4] == 'G' && sentence_buffer[5] == 'A')
        return NMEA_GGA;

    if(sentence_buffer[3] == 'R' && sentence_buffer[4] == 'M' && sentence_buffer[5] == 'C')
        return NMEA_RMC;

    if(sentence_buffer[3] == 'G' && sentence_buffer[4] == 'S' && sentence_buffer[5] == 'A')
        return NMEA_GSA;

    if(sentence_buffer[3] == 'G' && sentence_buffer[4] == 'S' && sentence_buffer[5] == 'V')
        return NMEA_GSV;

    if(sentence_buffer[3] == 'V' && sentence_buffer[4] == 'T' && sentence_buffer[5] == 'G')
        return NMEA_VTG;

    if(sentence_buffer[3] == 'G' && sentence_buffer[4] == 'L' && sentence_buffer[5] == 'L')
        return NMEA_GLL;

    if(sentence_buffer[3] == 'Z' && sentence_buffer[4] == 'D' && sentence_buffer[5] == 'A')
        return NMEA_ZDA;

    return NMEA_UNKNOWN;
}

static double gps_nmea_to_decimal(double raw, char direction)
{
    int32_t degree = (int32_t)(raw / 100);

    double minimum = raw - (degree * 100);
    double decimal = degree + (minimum / 60.0);

    if(direction == 'S' || direction == 'W') decimal *= -1.0;

    return decimal;
}

void gps_nmea_parse_gga(gps_data_t* gps_data, uint8_t* sentence_buffer)
{
    char* sentence_token = strtok((char*)sentence_buffer, ",");
    uint32_t sentence_field = 0;

    double raw_latitude  = 0;
    double raw_longitude = 0;

    char direction_latitude  = 'N';
    char direction_longitude = 'E';

    while(sentence_token != NULL)
    {
        switch(sentence_field)
        {
            case 2: 
                raw_latitude = atof(sentence_token); 
                break;
            case 3: 
                direction_latitude = sentence_token[0]; 
                break;
            case 4: 
                raw_longitude = atof(sentence_token); 
                break;
            case 5: 
                direction_longitude = sentence_token[0]; 
                break;
            case 6: 
                gps_data->gps_fix_quality = atoi(sentence_token); 
                break;
            case 7: 
                gps_data->gps_satellites = atoi(sentence_token); 
                break;
            case 9: 
                gps_data->gps_altitude = atof(sentence_token); 
                break;
        }

        sentence_token = strtok(NULL, ",");
        sentence_field++;
    }

    gps_data->gps_latitude  = gps_nmea_to_decimal(raw_latitude, direction_latitude);
    gps_data->gps_longitude = gps_nmea_to_decimal(raw_longitude, direction_longitude);
}

void gps_nmea_parse_rmc(gps_data_t* gps_data, uint8_t* sentence_buffer)
{
    char* sentence_token = strtok((char*)sentence_buffer, ",");
    uint32_t sentence_field = 0;

    double raw_latitude  = 0;
    double raw_longitude = 0;

    char direction_latitude  = 'N';
    char direction_longitude = 'E';

    while(sentence_token != NULL)
    {
        switch(sentence_field)
        {
            case 2:
                gps_data->gps_valid = (sentence_token[0] == 'A');
                break;
            case 3:
                raw_latitude = atof(sentence_token);
                break;
            case 4:
                direction_latitude = sentence_token[0];
                break;
            case 5:
                raw_longitude = atof(sentence_token);
                break;
            case 6:
                direction_longitude = sentence_token[0];
                break;
            case 7:
                gps_data->gps_speed_knots = atof(sentence_token);
                break;
        }

        sentence_token = strtok(NULL, ",");
        sentence_field++;
    }

    gps_data->gps_latitude  = gps_nmea_to_decimal(raw_latitude, direction_latitude);
    gps_data->gps_longitude = gps_nmea_to_decimal(raw_longitude, direction_longitude);
}


void gps_nmea_parse_gsa(gps_data_t* gps_data, uint8_t* sentence_buffer)
{
    char* sentence_token = strtok((char*)sentence_buffer, ",");
    uint32_t sentence_field = 0;

    while(sentence_token != NULL)
    {
        switch(sentence_field)
        {
            case 2:  
                gps_data->gps_fix_quality = atoi(sentence_token);
                break;
        }

        sentence_token = strtok(NULL, ",");
        sentence_field++;
    }
}


void gps_nmea_parse_gsv(gps_data_t* gps_data, uint8_t* sentence_buffer)
{
    char* sentence_token = strtok((char*)sentence_buffer, ",");
    uint32_t sentence_field = 0;

    while(sentence_token != NULL)
    {
        switch(sentence_field)
        {
            case 3:   
                gps_data->gps_satellites = atoi(sentence_token);
                break;
        }

        sentence_token = strtok(NULL, ",");
        sentence_field++;
    }
}


void gps_nmea_parse_gll(gps_data_t* gps_data, uint8_t* sentence_buffer)
{
    char* sentence_token = strtok((char*)sentence_buffer, ",");
    uint32_t sentence_field = 0;

    double raw_latitude  = 0;
    double raw_longitude = 0;

    char direction_latitude  = 'N';
    char direction_longitude = 'E';

    while(sentence_token != NULL)
    {
        switch(sentence_field)
        {
            case 1:
                raw_latitude = atof(sentence_token);
                break;
            case 2:
                direction_latitude = sentence_token[0];
                break;
            case 3:
                raw_longitude = atof(sentence_token);
                break;
            case 4:
                direction_longitude = sentence_token[0];
                break;
            case 6:
                gps_data->gps_valid = (sentence_token[0] == 'A');
                break;
        }

        sentence_token = strtok(NULL, ",");
        sentence_field++;
    }

    gps_data->gps_latitude  = gps_nmea_to_decimal(raw_latitude, direction_latitude);
    gps_data->gps_longitude = gps_nmea_to_decimal(raw_longitude, direction_longitude);
}


void gps_nmea_parse_vtg(gps_data_t* gps_data, uint8_t* sentence_buffer)
{
    char* sentence_token = strtok((char*)sentence_buffer, ",");
    uint32_t sentence_field = 0;

    while(sentence_token != NULL)
    {
        switch(sentence_field)
        {
            case 5:
                gps_data->gps_speed_knots = atof(sentence_token);
                break;
        }

        sentence_token = strtok(NULL, ",");
        sentence_field++;
    }
}


// Still need to implement this to get time and date
void gps_nmea_parse_zda(gps_data_t* gps_data, uint8_t* sentence_buffer)
{
    char* sentence_token = strtok((char*)sentence_buffer, ",");
    uint32_t sentence_field = 0;

    while(sentence_token != NULL)
    {
        switch(sentence_field)
        {
            case 1: break;
            case 2: break;
            case 3: break;
            case 4: break;
        }

        sentence_token = strtok(NULL, ",");
        sentence_field++;
    }
}