#ifndef __CAB_DATATYPES_H
#define __CAB_DATATYPES_H

#include "csb_array_typed_wrapper.h"
#include "csb_array_view_typed_wrapper.h"
#include "csb_definitions.h"

struct __attribute__((__packed__)) pointf2
{
	float x;
	float y;
};

CSB_ARRAY_VIEW_TYPED_DEC(struct pointf2, pointf2)

enum cab_err : cb_uint
{
	CAB_ERR_NONE,
	CAB_ERR_NULL_INPUT,
	CAB_ERR_BAD_INPUT,
	CAB_ERR_DATA_STRUCTURE,
};

#endif
