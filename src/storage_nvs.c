#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/fs/nvs.h>

#include <zephyr/pm/device.h>

#include "storage_nvs.h"

#define NVS_PARTITION		storage_partition
#define NVS_PARTITION_DEVICE	FIXED_PARTITION_DEVICE(NVS_PARTITION)
#define NVS_PARTITION_OFFSET	FIXED_PARTITION_OFFSET(NVS_PARTITION)

#define NVS_KEYBOARD_KEY_ID 10
#define NVS_DEVICE_ID 12


LOG_MODULE_REGISTER(STORAGE_MODULE, CONFIG_LOG_DEFAULT_LEVEL);

const struct device *spi_flash_dev;

static int flash_set_suspend() {
	int ret = pm_device_action_run(spi_flash_dev, PM_DEVICE_ACTION_SUSPEND);
	if(ret) { 
		LOG_ERR("could not suspend qspi flash device %s", spi_flash_dev->name);
	}
	return ret;	
}

static struct nvs_fs fs;

int init_internal_storage() {	
	LOG_INF("init internal storage");	
	
	struct flash_pages_info info;
	fs.flash_device = NVS_PARTITION_DEVICE;
	if (!device_is_ready(fs.flash_device)) {
		LOG_ERR("%s: device not ready.\n", fs.flash_device->name);
		return ENODEV;
	}
    int rc = 0;	



	LOG_INF("flash device found: %s", fs.flash_device->name);
		
	fs.offset = NVS_PARTITION_OFFSET; 			
	
	rc = flash_get_page_info_by_offs(fs.flash_device, fs.offset, &info);
	if (rc) {
		LOG_ERR("Unable to get page info\n");
		return -1;
	}
	fs.sector_size = info.size;
	fs.sector_count = 3U; 

	rc = nvs_mount(&fs);
	LOG_INF("fs sector size = %d", info.size);
	if (rc) {
		LOG_ERR("internal flash init failed, rc=%d", rc);		
	}  
	uint8_t identifier[2] = {0};
	rc |= write_device_identifier(identifier);
	rc |= set_keyboard_key(identifier);
	return rc;
}

int write_device_identifier(uint8_t *identifier) {
	int ret = nvs_write(&fs, NVS_DEVICE_ID, identifier, 2*sizeof(uint8_t) );
	if(ret < 0) {
		LOG_ERR("error writing device identifier");
	}
	return ret;
}

int read_device_identifier(uint8_t *identifier) {
	int ret = nvs_read(&fs, NVS_DEVICE_ID, identifier, 2*sizeof(uint8_t) );
	if(ret < 0) {
		LOG_ERR("reading device identifier");
	}
	return ret;
}

int init_storage() {	
	LOG_INF("init storage");
    int rc = 0;
	rc |= init_internal_storage();

	return 0;
	
	spi_flash_dev = DEVICE_DT_GET(DT_ALIAS(spi_flash0));	
	if (!device_is_ready(spi_flash_dev)) {
		LOG_ERR("%s: device not ready.\n", spi_flash_dev->name);
		return rc;
	}
	
    struct flash_pages_info info;

	LOG_INF("flash device found: %s", spi_flash_dev->name);	
	
	rc = flash_get_page_info_by_offs(spi_flash_dev, 0, &info);
	if (rc) {
		LOG_ERR("Unable to get page info\n");
		return rc;
	}
		
	rc |= flash_set_suspend();	
	return rc;
}

int set_keyboard_key(uint8_t *key) {
	int err = nvs_write(&fs, NVS_KEYBOARD_KEY_ID, key, sizeof(uint8_t));	
	if(err < 0) {
		LOG_ERR("nvs keyboard key error");
	} else {
		LOG_INF("wrote key: %u", *key);
	}
	return err;
}

int get_keyboard_key(uint8_t *key) {	
	int err = nvs_read(&fs, NVS_KEYBOARD_KEY_ID, key, sizeof(uint8_t));
	if (err < 0) {
		LOG_ERR("error getting storageid");
		
	} else {	
		LOG_INF("retreived key %u", *key);
	}
	return err;
}

SYS_INIT(init_storage, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);