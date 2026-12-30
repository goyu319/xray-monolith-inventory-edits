////////////////////////////////////////////////////////////////////////////
//	Module 		: stalker_animation_data_storage.h
//	Created 	: 13.10.2005
//  Modified 	: 13.10.2005
//	Author		: Dmitriy Iassenev
//	Description : Stalker animation data storage
////////////////////////////////////////////////////////////////////////////

#pragma once

#include "../Include/xrRender/KinematicsAnimated.h"

class CStalkerAnimationData;
class IKinematicsAnimated;

class CStalkerAnimationDataStorage
{
public:
	// GOYU 2026-12-30: keyed by the motion sets themselves. The key used to be the first visual that had them; that
	// visual can be deleted (a script changes an NPC's model) and every later lookup then read freed memory.
	typedef xr_vector<shared_motions> MOTION_SETS;
	typedef std::pair<MOTION_SETS, CStalkerAnimationData*> OBJECT;
	typedef xr_vector<OBJECT> OBJECTS;

private:
	OBJECTS m_objects;

public:
	virtual ~CStalkerAnimationDataStorage();
	const CStalkerAnimationData* object(IKinematicsAnimated* skeleton_animated);
	void clear();
};

IC CStalkerAnimationDataStorage& stalker_animation_data_storage();

extern CStalkerAnimationDataStorage* g_stalker_animation_data_storage;

#include "stalker_animation_data_storage_inline.h"
