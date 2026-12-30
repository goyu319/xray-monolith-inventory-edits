////////////////////////////////////////////////////////////////////////////
//	GOYU 2026-12-30: runs a step and survives an access violation in it.
//	A native fault inside a Lua-called method passes through Lua's pcall and is only caught by CScriptBinder,
//	which then drops the whole script binder of the caller. When the caller is the actor's update, that is the
//	"busy hands" state for the rest of the session. The guard keeps the fault local and logs where it happened;
//	addresses are printed relative to the exe, so the build's pdb resolves them.
////////////////////////////////////////////////////////////////////////////

#pragma once

namespace goyu_fault_guard
{
inline LONG filter(EXCEPTION_POINTERS* info, LPCSTR step, LPCSTR object, LPCSTR visual)
{
	// Lua errors and C++ exceptions are somebody else's business
	if (info->ExceptionRecord->ExceptionCode != EXCEPTION_ACCESS_VIOLATION)
		return EXCEPTION_CONTINUE_SEARCH;

	const size_t base = size_t(GetModuleHandle(NULL));
	Msg("! [GOYU fault] %s of [%s] visual [%s]: access violation at exe+0x%zx, %s address 0x%zx", step, object, visual,
	    size_t(info->ExceptionRecord->ExceptionAddress) - base,
	    info->ExceptionRecord->ExceptionInformation[0] ? "write to" : "read from",
	    size_t(info->ExceptionRecord->ExceptionInformation[1]));

	void* frames[40];
	const u16 count = RtlCaptureStackBackTrace(0, 40, frames, NULL);
	for (u16 i = 0; i < count; ++i)
		Msg("! [GOYU fault]   #%u exe+0x%zx", u32(i), size_t(frames[i]) - base);
	return EXCEPTION_EXECUTE_HANDLER;
}

template <typename F>
bool run(F& step_body, LPCSTR step, LPCSTR object, LPCSTR visual)
{
	__try
	{
		step_body();
		return true;
	}
	__except (filter(GetExceptionInformation(), step, object, visual))
	{
		return false;
	}
}
} // namespace goyu_fault_guard
