#include "stdafx.h"
#pragma hdrstop
#include "detailmodel.h"

#if defined(USE_DX11)
#include "../xrRenderDX10/dx10BufferUtils.h"

// Grass instancing (SSS 24 / Atmospherics, Demonized's code): the vertex the instanced grass shaders read
namespace
{
struct vertInstanced
{
	Fvector4 pos_frac; // position, height fraction (as the batched vertices carry it)
	Fvector2 uv;
};
static_assert(sizeof(vertInstanced) == 24, "float4 position + float2 uv");

D3DVERTEXELEMENT9 dwDeclInstanced[] =
{
	{0, 0, D3DDECLTYPE_FLOAT4, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_POSITION, 0}, // pos, frac
	{0, 16, D3DDECLTYPE_FLOAT2, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_TEXCOORD, 0}, // uv
	D3DDECL_END()
};
}
#endif

CDetail::~CDetail()
{
}

void CDetail::Unload()
{
	if (vertices)
	{
		xr_free(vertices);
		vertices = 0;
	}
	if (indices)
	{
		xr_free(indices);
		indices = 0;
	}
	shader.destroy();
#if defined(USE_DX11)
	hw_Geom.destroy();
	_RELEASE(hw_IB);
	_RELEASE(hw_VB);
	hw_Tried = false;
#endif
}

#if defined(USE_DX11)
// The model's own vertex / index buffers for the instanced grass shaders, made at its first instanced draw
bool CDetail::hw_LoadInstanced()
{
	if (hw_Tried)
		return hw_VB && hw_IB;
	hw_Tried = true;
	if (!vertices || !indices || !number_vertices || !number_indices)
		return false;
	xr_vector<vertInstanced> data(number_vertices);
	const float height = bv_bb.max.y - bv_bb.min.y;
	for (u32 v = 0; v < number_vertices; v++)
	{
		const fvfVertexIn& source = vertices[v];
		// the height fraction the waving reads, as the batched vertices carry it (P.y / model height)
		data[v].pos_frac.set(source.P.x, source.P.y, source.P.z, height > 0.f ? source.P.y / height : 0.f);
		data[v].uv.set(source.u, source.v);
	}
	if (FAILED(dx10BufferUtils::CreateVertexBuffer(&hw_VB, data.data(), number_vertices * sizeof(vertInstanced))) ||
		FAILED(dx10BufferUtils::CreateIndexBuffer(&hw_IB, indices, number_indices * sizeof(u16))))
	{
		_RELEASE(hw_IB);
		_RELEASE(hw_VB);
		return false;
	}
	hw_Geom.create(dwDeclInstanced, hw_VB, hw_IB);
	return true;
}
#endif

void CDetail::transfer(Fmatrix& mXform, fvfVertexOut* vDest, u32 C, u16* iDest, u32 iOffset)
{
	// Transfer vertices
	{
		CDetail::fvfVertexIn *srcIt = vertices, *srcEnd = vertices + number_vertices;
		CDetail::fvfVertexOut* dstIt = vDest;
		for (; srcIt != srcEnd; srcIt++, dstIt++)
		{
			mXform.transform_tiny(dstIt->P, srcIt->P);
			dstIt->C = C;
			dstIt->u = srcIt->u;
			dstIt->v = srcIt->v;
		}
	}

	// Transfer indices (in 32bit lines)
	VERIFY(iOffset<65535);
	{
		u32 item = (iOffset << 16) | iOffset;
		u32 count = number_indices / 2;
		LPDWORD sit = LPDWORD(indices);
		LPDWORD send = sit + count;
		LPDWORD dit = LPDWORD(iDest);
		for (; sit != send; dit++, sit++) *dit = *sit + item;
		if (number_indices & 1)
			iDest[number_indices - 1] = u16(indices[number_indices - 1] + u16(iOffset));
	}
}

void CDetail::transfer(Fmatrix& mXform, fvfVertexOut* vDest, u32 C, u16* iDest, u32 iOffset, float du, float dv)
{
	// Transfer vertices
	{
		CDetail::fvfVertexIn *srcIt = vertices, *srcEnd = vertices + number_vertices;
		CDetail::fvfVertexOut* dstIt = vDest;
		for (; srcIt != srcEnd; srcIt++, dstIt++)
		{
			mXform.transform_tiny(dstIt->P, srcIt->P);
			dstIt->C = C;
			dstIt->u = srcIt->u + du;
			dstIt->v = srcIt->v + dv;
		}
	}

	// Transfer indices (in 32bit lines)
	VERIFY(iOffset<65535);
	{
		u32 item = (iOffset << 16) | iOffset;
		u32 count = number_indices / 2;
		LPDWORD sit = LPDWORD(indices);
		LPDWORD send = sit + count;
		LPDWORD dit = LPDWORD(iDest);
		for (; sit != send; dit++, sit++) *dit = *sit + item;
		if (number_indices & 1)
			iDest[number_indices - 1] = u16(indices[number_indices - 1] + u16(iOffset));
	}
}

void CDetail::Load(IReader* S)
{
	// Shader
	string256 fnT, fnS;
	S->r_stringZ(fnS, sizeof(fnS));
	S->r_stringZ(fnT, sizeof(fnT));
	shader.create(fnS, fnT);
	shader_name = fnS;

	// Params
	m_Flags.assign(S->r_u32());
	m_fMinScale = S->r_float();
	m_fMaxScale = S->r_float();
	number_vertices = S->r_u32();
	number_indices = S->r_u32();
	R_ASSERT(0==(number_indices%3));

	// Vertices                             
	u32 size_vertices = number_vertices * sizeof(fvfVertexIn);
	vertices = xr_alloc<CDetail::fvfVertexIn>(number_vertices);
	S->r(vertices, size_vertices);

	// Indices
	u32 size_indices = number_indices * sizeof(u16);
	indices = xr_alloc<u16>(number_indices);
	S->r(indices, size_indices);

	// Validate indices
#ifdef DEBUG
	for (u32 idx = 0; idx<number_indices; idx++)
		R_ASSERT	(indices[idx]<(u16)number_vertices);
#endif

	// Calc BB & SphereRadius
	bv_bb.invalidate();
	for (u32 i = 0; i < number_vertices; i++)
		bv_bb.modify(vertices[i].P);
	bv_bb.getsphere(bv_sphere.P, bv_sphere.R);

#ifndef _EDITOR
	Optimize();
#endif
}

#ifndef _EDITOR
#include "xrstripify.h"

void CDetail::Optimize()
{
	xr_vector<u16> vec_indices, vec_permute;
	const int cache = HW.Caps.geometry.dwVertexCache;

	// Stripify
	vec_indices.assign(indices, indices + number_indices);
	vec_permute.resize(number_vertices);
	int vt_old = xrSimulate(vec_indices, cache);
	xrStripify(vec_indices, vec_permute, cache, 0);
	int vt_new = xrSimulate(vec_indices, cache);
	if (vt_new < vt_old)
	{
		// Msg					("* DM: %d verts, %d indices, VT: %d/%d",number_vertices,number_indices,vt_old,vt_new);

		// Copy faces
		CopyMemory(indices, &*vec_indices.begin(), vec_indices.size()*sizeof(u16));

		// Permute vertices
		xr_vector<fvfVertexIn> verts;
		verts.assign(vertices, vertices + number_vertices);
		for (u32 i = 0; i < verts.size(); i++)
			vertices[i] = verts[vec_permute[i]];
	}
}
#endif
