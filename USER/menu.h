/**
 ******************************************************************************
 * @file    menu.h — Keil MDK 移植版
 ******************************************************************************
 */

#ifndef __MENU_H
#define __MENU_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"
#include "config.h"

typedef struct {
    uint8_t  id;
    char     name[MENU_ITEM_NAME_MAX];
} MenuItem;

typedef enum {
    MENU_ACTION_NONE      = 0,
    MENU_ACTION_REDRAW    = 1,
    MENU_ACTION_START_TASK = 2
} MenuAction;

#define MENU_PAGE_COUNT     2U

void        Menu_Init(void);
MenuAction  Menu_ProcessKey(uint8_t key);
uint8_t     Menu_GetSelectedTask(void);
uint8_t     Menu_NeedsRedraw(void);
void        Menu_DoRedraw(void);
void        Menu_DisplayPage(uint8_t page, uint8_t cursor);
void        Menu_HighlightItem(uint8_t page, uint8_t cursor, uint8_t clear_prev);

extern MenuItem g_menu_items[TASK_COUNT];

#ifdef __cplusplus
}
#endif

#endif
