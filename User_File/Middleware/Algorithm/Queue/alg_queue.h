/**
 * @file alg_queue.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 静态内存队列结构
 * @version 0.1
 * @date 2024-07-15 0.1 新增
 *
 * @copyright USTC-RoboWalker (c) 2024
 *
 */

#ifndef ALG_QUEUE_H
#define ALG_QUEUE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief Reusable, 循环队列本体
 *
 */
typedef struct Struct_Queue
{
    uint8_t *Buffer;
    size_t Elem_Size;
    size_t Max_Size;
    size_t Front;
    size_t Rear;
    size_t Length;
} Struct_Queue;

#define ALG_QUEUE_DEFINE(name, type, max_size)                                        \
    static uint8_t name##_storage[sizeof(type[(max_size) > 0 ? (max_size) : -1])]; \
    static Struct_Queue name = {name##_storage, sizeof(type), (max_size), 0, 0, 0}

bool Queue_Init(Struct_Queue *self, void *storage, size_t elem_size, size_t max_size);
bool Queue_Push(Struct_Queue *self, const void *value);
bool Queue_Pop(Struct_Queue *self, void *value);
bool Queue_Get_Front(const Struct_Queue *self, void *value);
bool Queue_Get_Rear(const Struct_Queue *self, void *value);
size_t Queue_Get_Length(const Struct_Queue *self);
void Queue_Clear(Struct_Queue *self);

#ifdef __cplusplus
}
#endif

#endif
