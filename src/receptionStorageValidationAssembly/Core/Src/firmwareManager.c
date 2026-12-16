#include "firmwareManager.h"
#include <string.h>

uint8_t ValidateImage(const FirmwareHeader *header, 
    const uint8_t packets_recieved[MAX_FRAGMENTS])
{
    if (header -> imageSize == 0 ||
        header -> totalFragments == 0 ||
        header -> totalFragments > MAX_FRAGMENTS)
    {
        return 0;
    }
    
    for (int i = 0; i < header -> totalFragments; i++)
    {
        if (packets_recieved[i] == 0)
        {
            return 0;
        }
        
    }
    
    return 1;
}

void AssembleFirmwareImage(
    const char packet[MAX_FRAGMENTS][FRAGMENT_SIZE + 1],
    uint16_t total_packets,
    char firmwareImage[MAX_IMAGE_SIZE + 1]
){
    firmwareImage[0] = '\0';

    for (int i = 0; i < total_packets; i++)
    {
        strcat(firmwareImage, packet[i]);
    }
    
}