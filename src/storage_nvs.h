#ifndef LSM6DSL_STORAGE_H
#define LSM6DSL_STORAGE_H

#define FLASH_SIZE      (2 * 1024 * 1024)    // 2 MB in bytes
#define FLASH_SECTOR_SIZE 4096               // 4 KB in bytes
#define FLASH_SECTOR_COUNT (FLASH_SIZE / FLASH_SECTOR_SIZE)
#define FLASH_PAGE_SIZE 256





/// @brief 2 byte identifier
/// @param identifier 
/// @return 
int read_device_identifier(uint8_t *identifier);
int write_device_identifier(uint8_t *identifier);

/// @brief the 1 byte choosen keyboard key
/// @param key 
/// @return 
int set_keyboard_key(uint8_t *key);
int get_keyboard_key(uint8_t *key);


#endif