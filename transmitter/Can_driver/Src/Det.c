/*
 * Det.c
 *
 *  Created on: Nov 28, 2026
 *      Author: ht200
 */
#include "Det.h"

 uint16 Det_LastModuleId;
 uint8  Det_LastInstanceId;
 uint8  Det_LastApiId;
 uint8  Det_LastErrorId;
 uint32 Det_ErrorCount;
 uint32 Det_RuntimeErrorCount;

Std_ReturnType Det_ReportError(
    uint16 ModuleId,
    uint8 InstanceId,
    uint8 ApiId,
    uint8 ErrorId)
{
    Det_LastModuleId   = ModuleId;
    Det_LastInstanceId = InstanceId;
    Det_LastApiId      = ApiId;
    Det_LastErrorId    = ErrorId;

    Det_ErrorCount++;

    return E_OK;
}
Std_ReturnType Det_ReportRuntimeError(uint16 ModuleId, uint8 InstanceId,
                                      uint8 ApiId, uint8 ErrorId)
{
    (void)InstanceId;
    Det_LastModuleId = ModuleId;
    Det_LastApiId    = ApiId;
    Det_LastErrorId  = ErrorId;
    Det_RuntimeErrorCount++;
    return E_OK;
}



