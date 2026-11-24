#ifndef WIFI_H
#define WIFI_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Khởi tạo NVS và phát Wi-Fi ở chế độ Access Point (SoftAP: Robot_DACN_Test / 12345678)
 */
void wifi_init_softap(void);

#ifdef __cplusplus
}
#endif

#endif // WIFI_H
