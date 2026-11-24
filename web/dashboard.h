#ifndef DASHBOARD_H
#define DASHBOARD_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Chuỗi HTML/CSS/JS của giao diện điều khiển & giám sát Web Dashboard
 */
extern const char HTML_GUI[];

/**
 * @brief Trả về con trỏ tới nội dung trang Web Dashboard
 */
const char* dashboard_get_html(void);

#ifdef __cplusplus
}
#endif

#endif // DASHBOARD_H
