#include "task_key.h"

#define TASK_KEY_MS_TO_TICKS(ms)       (((ms) + TASK_KEY_SCAN_PERIOD_MS - 1U) / TASK_KEY_SCAN_PERIOD_MS)
#define TASK_KEY_DEBOUNCE_TICKS        TASK_KEY_MS_TO_TICKS(TASK_KEY_DEBOUNCE_MS)

static uint8_t TaskKey_Key1Count = 0;

int task = TASK_MODE_NONE;

typedef struct
{
	uint8_t last_raw_state;
	uint8_t stable_state;
	uint8_t last_stable_state;
	uint16_t debounce_ticks;
} TaskKey_DebounceState;

static TaskKey_DebounceState TaskKey_Key1State = {0};
static TaskKey_DebounceState TaskKey_Key2State = {0};

static uint8_t TaskKey1_ReadPressed(void)
{
	return (GPIO_ReadInputDataBit(TASK_KEY1_GPIO_PORT, TASK_KEY1_GPIO_PIN) == TASK_KEY1_ACTIVE_LEVEL) ? 1U : 0U;
}

static uint8_t TaskKey2_ReadPressed(void)
{
	return (GPIO_ReadInputDataBit(TASK_KEY2_GPIO_PORT, TASK_KEY2_GPIO_PIN) == TASK_KEY2_ACTIVE_LEVEL) ? 1U : 0U;
}

static uint8_t TaskKey_GetReleaseClick(TaskKey_DebounceState *key_state, uint8_t raw_state)
{

	if(raw_state != key_state->last_raw_state)
	{
		key_state->last_raw_state = raw_state;
		key_state->debounce_ticks = 0;
	}
	else if(key_state->debounce_ticks < TASK_KEY_DEBOUNCE_TICKS)
	{
		key_state->debounce_ticks++;
		if(key_state->debounce_ticks >= TASK_KEY_DEBOUNCE_TICKS)
		{
			key_state->stable_state = raw_state;
		}
	}

	if(key_state->stable_state != key_state->last_stable_state)
	{
		key_state->last_stable_state = key_state->stable_state;
		if(key_state->stable_state == 0)
		{
			return 1U;
		}
	}

	return 0U;
}

static void TaskKey_AddKey1Count(uint8_t add_count)
{
	if((TaskKey_Key1Count + add_count) > TASK_KEY1_COUNT_MAX)
	{
		TaskKey_Key1Count = 0;
	}
	else
	{
		TaskKey_Key1Count += add_count;
	}
}

void TaskKey_Init(void)
{
	GPIO_InitTypeDef gpio_init_structure;

	RCC_AHB1PeriphClockCmd(TASK_KEY1_GPIO_CLK | TASK_KEY2_GPIO_CLK, ENABLE);

	gpio_init_structure.GPIO_Pin = TASK_KEY1_GPIO_PIN;
	gpio_init_structure.GPIO_Mode = GPIO_Mode_IN;
	gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
	gpio_init_structure.GPIO_OType = GPIO_OType_PP;
	gpio_init_structure.GPIO_PuPd = GPIO_PuPd_DOWN;
	GPIO_Init(TASK_KEY1_GPIO_PORT, &gpio_init_structure);

	gpio_init_structure.GPIO_Pin = TASK_KEY2_GPIO_PIN;
	GPIO_Init(TASK_KEY2_GPIO_PORT, &gpio_init_structure);

	TaskKey_ResetSelection();
}

void TaskKey_Update(void)
{
	if(task != TASK_MODE_NONE)
	{
		return;
	}

	if(TaskKey_GetReleaseClick(&TaskKey_Key1State, TaskKey1_ReadPressed()) != 0)
	{
		TaskKey_AddKey1Count(1U);
		return;
	}

	if(TaskKey_GetReleaseClick(&TaskKey_Key2State, TaskKey2_ReadPressed()) != 0)
	{
		if((TaskKey_Key1Count >= TASK_MODE_1) && (TaskKey_Key1Count <= TASK_MODE_MAX))
		{
			task = TaskKey_Key1Count;
		}
	}
}

uint8_t TaskKey_GetSelectedMode(void)
{
	return (uint8_t)task;
}

uint8_t TaskKey_GetKey1Count(void)
{
	return TaskKey_Key1Count;
}

void TaskKey_ResetSelection(void)
{
	task = TASK_MODE_NONE;
	TaskKey_Key1Count = 0;
}
