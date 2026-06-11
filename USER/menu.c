/**
 ******************************************************************************
 * @file    menu.c — Keil MDK 移植版（逻辑与 CubeIDE 版一致）
 ******************************************************************************
 */

#include "menu.h"
#include "lcd.h"
#include "key.h"
#include <string.h>
#include <stdio.h>

MenuItem g_menu_items[TASK_COUNT] = {
    {1, "1.One Num"}, {2, "2.One Shape"}, {3, "3.Multi Num & Shape"},
    {4, "4.Hit Body"}, {5, "5.Hit Head"}, {6, "6.Maze"}, {7, "7.Custom"},
    {8, "8.Laser Debug"},
};

static uint8_t s_page = 0U, s_cursor = 0U, s_selected_task = 1U, s_need_redraw = 1U;

#define TITLE_BAR_Y    0U
#define TITLE_BAR_H    23U
#define ITEM_ROW_BASE_Y 30U
#define ITEM_ROW_HEIGHT 41U
#define ITEM_ROW_FILL_H 35U
#define ITEM_ROW_X0    5U
#define ITEM_ROW_X1    234U
#define ITEM_TEXT_X    16U
#define ITEM_TEXT_Y_OFF 10U
#define HINT_AREA_Y    248U

static void draw_one_row(uint8_t page, uint8_t row_idx, uint8_t hl);
static void update_selected(void) {
    uint8_t idx = (uint8_t)(s_page * MENU_ITEMS_PER_PAGE + s_cursor);
    if (idx < TASK_COUNT) s_selected_task = (uint8_t)(idx + 1U);
}

void Menu_Init(void) { s_page = 0U; s_cursor = 0U; s_selected_task = 1U; s_need_redraw = 1U; }
uint8_t Menu_GetItemCountOnPage(uint8_t p) { return (p <= 1U) ? 4U : 0U; }
uint8_t Menu_GetSelectedTask(void) { return s_selected_task; }
uint8_t Menu_NeedsRedraw(void) { return s_need_redraw; }
void Menu_DoRedraw(void) { Menu_DisplayPage(s_page, s_cursor); s_need_redraw = 0U; }

MenuAction Menu_ProcessKey(uint8_t key)
{
    if (key == KEY_NONE) return MENU_ACTION_NONE;

    /* KEY_8: 始终选中 Task 8 */
    if (key == KEY_8) {
        s_page = 1U; s_cursor = 3U; s_selected_task = 8U;
        s_need_redraw = 1U; return MENU_ACTION_REDRAW;
    }
    /* KEY_1~7: 直接映射到 Task 1~7 */
    if (key >= KEY_1 && key <= KEY_7) {
        uint8_t tidx = (uint8_t)(key - 1U), np = (uint8_t)(tidx / MENU_ITEMS_PER_PAGE);
        uint8_t nc = (uint8_t)(tidx % MENU_ITEMS_PER_PAGE);
        uint8_t op = s_page, oc = s_cursor;
        s_page = np; s_cursor = nc; s_selected_task = key;
        if (np != op) { s_need_redraw = 1U; return MENU_ACTION_REDRAW; }
        else { Menu_HighlightItem(s_page, nc, oc); return MENU_ACTION_NONE; }
    }
    /* KEY_9: 翻页 (Page 0 ↔ Page 1) */
    if (key == KEY_9) {
        s_page = (uint8_t)(s_page == 0U ? 1U : 0U); s_cursor = 0U;
        update_selected(); s_need_redraw = 1U; return MENU_ACTION_REDRAW;
    }
    /* KEY_10: 确认启动任务 */
    if (key == KEY_10) return MENU_ACTION_START_TASK;
    return MENU_ACTION_NONE;
}

static void draw_one_row(uint8_t page, uint8_t row_idx, uint8_t hl)
{
    uint16_t y0 = ITEM_ROW_BASE_Y + row_idx * ITEM_ROW_HEIGHT;
    uint8_t  ti = (uint8_t)(page * MENU_ITEMS_PER_PAGE + row_idx);
    uint16_t sp = POINT_COLOR, sb = BACK_COLOR;
    char buf[MENU_ITEM_NAME_MAX + 4];
    if (ti >= TASK_COUNT) { LCD_Fill(ITEM_ROW_X0, y0, ITEM_ROW_X1, y0 + ITEM_ROW_FILL_H, BACK_COLOR); return; }
    if (hl) {
        LCD_Fill(ITEM_ROW_X0, y0, ITEM_ROW_X1, y0 + ITEM_ROW_FILL_H, POINT_COLOR);
        POINT_COLOR = sb; BACK_COLOR = sp;
        sprintf(buf, ">%s", g_menu_items[ti].name);
    } else {
        LCD_Fill(ITEM_ROW_X0, y0, ITEM_ROW_X1, y0 + ITEM_ROW_FILL_H, BACK_COLOR);
        sprintf(buf, " %s", g_menu_items[ti].name);
    }
    LCD_ShowString(ITEM_TEXT_X, (uint16_t)(y0 + ITEM_TEXT_Y_OFF), 220U, 16U, 16U, (uint8_t *)buf);
    POINT_COLOR = sp; BACK_COLOR = sb;
}

void Menu_DisplayPage(uint8_t page, uint8_t cursor)
{
    uint8_t i, cnt; char tb[24]; uint16_t sp = POINT_COLOR, sb = BACK_COLOR;
    LCD_Clear(BACK_COLOR);
    LCD_Fill(0, TITLE_BAR_Y, 239, TITLE_BAR_Y + TITLE_BAR_H, BLUE);
    sprintf(tb, "Page %d/2       [MENU]", page + 1);
    POINT_COLOR = WHITE; LCD_ShowString(6U, 4U, 230U, 16U, 16U, (uint8_t *)tb);
    POINT_COLOR = sp;
    cnt = Menu_GetItemCountOnPage(page);
    if (cursor >= cnt && cnt > 0) cursor = (uint8_t)(cnt - 1U);
    for (i = 0U; i < MENU_ITEMS_PER_PAGE; i++)
        draw_one_row(page, i, (uint8_t)(i == cursor ? 1U : 0U));
    POINT_COLOR = GRAYBLUE;
    LCD_ShowString(10U, HINT_AREA_Y, 220U, 16U, 12U, (uint8_t *)"[9]Page Flip  [10]Start");
    LCD_ShowString(10U, (uint16_t)(HINT_AREA_Y + 18U), 220U, 16U, 12U, (uint8_t *)"[1~8]Select Task");
    POINT_COLOR = sp; BACK_COLOR = sb;
}

void Menu_HighlightItem(uint8_t page, uint8_t cursor, uint8_t clear_prev)
{
    uint8_t cnt = Menu_GetItemCountOnPage(page);
    if (cursor >= cnt && cnt > 0U) cursor = (uint8_t)(cnt - 1U);
    if (clear_prev < MENU_ITEMS_PER_PAGE && clear_prev != cursor) draw_one_row(page, clear_prev, 0U);
    if (cursor < cnt) draw_one_row(page, cursor, 1U);
}
