#ifndef DetailModelH
#define DetailModelH
#pragma once

#include "IRenderDetailModel.h"

class ECORE_API CDetail : public IRender_DetailModel
{
public:
#if defined(USE_DX11)
	// Grass instancing (SSS 24 / Atmospherics, Demonized's code): the model's own vertices (float4 position + height
	// fraction, float2 uv) and indices for the instanced grass shaders, made at its first instanced draw
	ref_geom hw_Geom;
	ID3DVertexBuffer* hw_VB = nullptr;
	ID3DIndexBuffer* hw_IB = nullptr;
	bool hw_Tried = false;
	bool hw_LoadInstanced();
#endif
	void Load(IReader* S);
	void Optimize();
	virtual void Unload();

	virtual void transfer(Fmatrix& mXform, fvfVertexOut* vDest, u32 C, u16* iDest, u32 iOffset);
	virtual void transfer(Fmatrix& mXform, fvfVertexOut* vDest, u32 C, u16* iDest, u32 iOffset, float du, float dv);
	virtual ~CDetail();
};
#endif
