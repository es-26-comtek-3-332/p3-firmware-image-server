#include "modtage.h"
#include "firmwareType.h"
#include "flashStorage.h"
#include "firmwareManager.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

extern UART_HandleTypeDef huart2;

extern FirmwareHeader header;
extern FirmwareMetadata metadata;

extern uint16_t total_packets;
extern uint8_t packets_recieved[MAX_FRAGMENTS];
extern uint32_t fragmentCRC[MAX_FRAGMENTS];

extern char packet[MAX_FRAGMENTS][FRAGMENT_SIZE + 1];
extern char firmwareImage[MAX_IMAGE_SIZE + 1];

extern uint8_t firmwareVersion;

#define COMMAND_BUFFER_SIZE 256

static uint8_t rx_char;
static uint16_t cmd_index = 0;

static char command[COMMAND_BUFFER_SIZE];

static volatile uint8_t commandReady = 0;

void ClearImage(void);
uint32_t CalculateCRC(const char *data);

void communicateProcessCommand(void)
{
    if (!commandReady)
    {
        return;
    }

    if (strncmp(command, "header ", 7) == 0)
      {
        ClearImage();

        unsigned long size;
        unsigned int fragments;
        unsigned int version;
        unsigned long crc;
        int parsed = sscanf(command + 7, "%lu %u %u %lu", &size, &fragments, &version, &crc);

        if (parsed == 4)
        {
          header.imageSize = size;
          header.totalFragments = fragments;
          header.version = version;
          header.crc = crc;
        }
        else
        {
          HAL_UART_Transmit(
              &huart2,
              (uint8_t*)"Invalid Header\r\n",
              16,
              HAL_MAX_DELAY
            );

            goto command_done;
        }

        if (header.imageSize > (header.totalFragments * FRAGMENT_SIZE) || header.imageSize == 0 || header.totalFragments == 0)
        {
          HAL_UART_Transmit(&huart2, (uint8_t*)"Invalid Header\r\n", 16, HAL_MAX_DELAY);

          goto command_done;
        }
        
        if (header.totalFragments > MAX_FRAGMENTS)
        {
          HAL_UART_Transmit(&huart2, (uint8_t*)"Too Many Fragments\r\n", 20, HAL_MAX_DELAY);

          goto command_done;
        }
        

        StoreHeaderToFlash(&header);
        total_packets = header.totalFragments;

        HAL_UART_Transmit(&huart2, (uint8_t*)"Header Stored\r\n", 15, HAL_MAX_DELAY);
      }
      

      if (strncmp(command, "pkt ", 4) == 0)
      {
        uint16_t packetNummer = atoi(command + 4);

        char *crcPkt = strchr(command + 4, ' ');

        if (crcPkt == NULL)
        {
          HAL_UART_Transmit(&huart2, (uint8_t*)"Invalid Packet\r\n", 16,HAL_MAX_DELAY);

          goto command_done;
        }
        crcPkt++; 

        char *datapkt = strchr(crcPkt, ' ');
        if (datapkt == NULL)
        {
          HAL_UART_Transmit(&huart2, (uint8_t*)"Invalid Packet\r\n", 16,HAL_MAX_DELAY);

          goto command_done;
        }
        *datapkt = '\0';
        datapkt++;

        if (header.totalFragments == 0)
        {
          HAL_UART_Transmit(&huart2, (uint8_t*)"No header loaded\r\n", 18, HAL_MAX_DELAY);

          goto command_done;
        }
        

        if (packetNummer >= MAX_FRAGMENTS)
        {
          HAL_UART_Transmit(&huart2, (uint8_t*)"Invalid packet number\r\n", 23, HAL_MAX_DELAY);

          goto command_done;
        }

        if (packetNummer >= header.totalFragments)
        {
          HAL_UART_Transmit(&huart2, (uint8_t*)"Packet Outside Image Range\r\n", 28, HAL_MAX_DELAY);

          goto command_done;
        }
        
        if (strlen(datapkt) > FRAGMENT_SIZE)
        {
          HAL_UART_Transmit(&huart2, (uint8_t*)"Packet Too Large\r\n", 18, HAL_MAX_DELAY);

          goto command_done;
        }

        fragmentCRC[packetNummer] = strtoul(crcPkt, NULL, 10);
        strncpy(packet[packetNummer], datapkt, FRAGMENT_SIZE);

        packet[packetNummer][FRAGMENT_SIZE] = '\0';

        packets_recieved[packetNummer] = 1;

        SaveFragmentToFlash(packet, packets_recieved, fragmentCRC, total_packets);

        char buffer[50];

        for (int i = 0; i < total_packets; i++)
        {
          sprintf(buffer, "Pkt: %d, CRC: %lu\r\n", i, fragmentCRC[i]);

          HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
        }
        

        HAL_UART_Transmit(&huart2, (uint8_t*)"Packet OK\r\n", 11, HAL_MAX_DELAY);

        if (ValidateImage(&header, packets_recieved))
        {
          AssembleFirmwareImage(packet, total_packets, firmwareImage);

          if (strlen(firmwareImage) != header.imageSize)
          {
            HAL_UART_Transmit(&huart2, (uint8_t*)"Size Mismatch\r\n", 15, HAL_MAX_DELAY);

            goto command_done;
          }

          metadata.version = header.version;
          metadata.imageSize = strlen(firmwareImage);
          metadata.totalFragments = total_packets;
          metadata.crc = header.crc;

          uint16_t recivedFragments = 0;

          for (int i = 0; i < total_packets; i++)
          {
            if (packets_recieved[i])
            {
              recivedFragments++;
            }
          }
          
          metadata.recievedFragments = recivedFragments;

          StoreFirmwareImage(firmwareImage);
          StoreMetaDataToFlash(&metadata);

          char versionMsg[30];

          sprintf(versionMsg, "Firmware Version: %d\r\n", metadata.version);

          HAL_UART_Transmit(&huart2, (uint8_t*)versionMsg, strlen(versionMsg), HAL_MAX_DELAY);

          firmwareVersion++;

          HAL_UART_Transmit(&huart2, (uint8_t*)"Image Complete\r\n", 16, HAL_MAX_DELAY);

          HAL_UART_Transmit(&huart2, (uint8_t*)firmwareImage, strlen(firmwareImage), HAL_MAX_DELAY);

          HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n", 2, HAL_MAX_DELAY);
        }
      }  

      if (strncmp(command, "crc ", 4) == 0)
      {
        char *text = command + 4;

        uint32_t crc = CalculateCRC(text);

        char buffer[50];

        sprintf(buffer, "%lu\r\n", crc);

        HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
      }
      
      if (strcmp(command, "status") == 0)
      {
        char buffer[50];

        sprintf(buffer, "Version: %d\r\n", header.version);
        HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

        sprintf(buffer, "Image Size: %lu\r\n", header.imageSize);
        HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

        sprintf(buffer, "Total Packets: %u\r\n", header.totalFragments);
        HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

        sprintf(buffer, "CRC: %lu\r\n", header.crc);
        HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

        int recivedFragments = 0;
        for (int i = 0; i < total_packets && i < MAX_FRAGMENTS; i++)
        {
          if (packets_recieved[i])
          {
            recivedFragments++;
          }
        }
        sprintf(buffer, "Fragments Recieved: %d/%d\r\n", recivedFragments, total_packets);

        HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

        HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n", 2, HAL_MAX_DELAY);

        HAL_UART_Transmit(&huart2, (uint8_t*)"Missing Fragments:\r\n", 20, HAL_MAX_DELAY);

        for (size_t i = 0; i < total_packets && i < MAX_FRAGMENTS; i++)
        {        
          if (!packets_recieved[i])
          {
            sprintf(buffer, "%d\r\n", i);

            HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

            HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n", 2, HAL_MAX_DELAY);
          }
        }

        if (ValidateImage(&header, packets_recieved) == 1)
        {
          char buffer[30] = "Image Complete";

          HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
        }
        else
        {
          char buffer[30] = "Image Incomplete";

          HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
        }        
        
      }
      
      if (strcmp(command, "firmwareread") == 0)
      {
        char *image = (char*)0x08040000;

        HAL_UART_Transmit(&huart2, (uint8_t*)image, strlen(image), HAL_MAX_DELAY);

        HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n", 2, HAL_MAX_DELAY);
      }
      
      if (strcmp(command, "firmwareinfo") == 0)
      {
        char buffer[100];

        sprintf(buffer, 
          "Version: %d\r\n"
          "Size: %lu\r\n"
          "Fragments: %u\r\n"
          "Recivied: %u\r\n"
          "CRC: %lu\r\n", metadata.version, metadata.imageSize,metadata.totalFragments, metadata.recievedFragments, metadata.crc);

        HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
      }
      
      if (strcmp(command, "clearimage") == 0)
      {
        ClearImage();

        HAL_UART_Transmit(&huart2, (uint8_t*)"Image Cleared\r\n", 15, HAL_MAX_DELAY);
      }
      
      if (strncmp(command, "checksize ", 10) == 0)
      {
        char *text = command + 10;

        char buffer[50];

        sprintf(buffer, "Size: %u bytes\r\n", (unsigned int)strlen(text));

        HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
      }
      
      if (strncmp(command, "rollback", 8) == 0)
      {
        metadata.activeSlot = (metadata.activeSlot == 'A') ? 'B' : 'A';   
      }
    
    command_done:

    cmd_index = 0;
    commandReady = 0;
}

void communicateStartRecieve(void)
{
    HAL_UART_Receive_IT(&huart2, &rx_char, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart -> Instance == USART2)
    {
        if (rx_char != '\r' && rx_char != '\n')
        {
            if (!commandReady && cmd_index < COMMAND_BUFFER_SIZE - 1)
            {
                command[cmd_index++] = rx_char;
            }
        }
        else
        {
            if (!commandReady && cmd_index > 0)
            {
                command[cmd_index] = '\0';
                commandReady = 1;
            }
        }
        HAL_UART_Receive_IT(huart, &rx_char, 1);
    }
    
}
