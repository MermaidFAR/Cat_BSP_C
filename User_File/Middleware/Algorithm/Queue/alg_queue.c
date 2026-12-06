#include "alg_queue.h"
#include <string.h>

bool Queue_Init(Struct_Queue *self, void *storage, size_t elem_size, size_t max_size)
{
    if (!self || !storage || !elem_size || !max_size || max_size > SIZE_MAX / elem_size)
    {
        return false;
    }
    *self = (Struct_Queue){storage, elem_size, max_size, 0, 0, 0};
    return true;
}

bool Queue_Push(Struct_Queue *self, const void *value)
{
    if (!value || self->Length == self->Max_Size)
        return false;
    if (self->Length == 0)
    {
        self->Front = self->Rear = 0;
    }
    else
    {
        self->Rear = (self->Rear + 1) % self->Max_Size;
    }
    memcpy(self->Buffer + self->Rear * self->Elem_Size, value, self->Elem_Size);
    self->Length++;
    return true;
}

static bool Queue_Read(const Struct_Queue *self, size_t index, void *value)
{
    if (!value || !self->Length)
        return false;
    memcpy(value, self->Buffer + index * self->Elem_Size, self->Elem_Size);
    return true;
}

bool Queue_Get_Front(const Struct_Queue *self, void *value)
{
    return Queue_Read(self, self->Front, value);
}

bool Queue_Get_Rear(const Struct_Queue *self, void *value)
{
    return Queue_Read(self, self->Rear, value);
}

bool Queue_Pop(Struct_Queue *self, void *value)
{
    if (!Queue_Get_Front(self, value))
        return false;
    self->Front = (self->Front + 1) % self->Max_Size;
    self->Length--;
    return true;
}

size_t Queue_Get_Length(const Struct_Queue *self)
{
    return self->Length;
}

void Queue_Clear(Struct_Queue *self)
{
    self->Front = self->Rear = self->Length = 0;
}
