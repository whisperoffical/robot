#pragma once

#include <string_view>
#include <type_traits>

// Minimal fallback implementation for environments where the upstream
// magic_enum package is unavailable via CMake.
//
// This is sufficient for this package because it only uses
// `magic_enum::enum_name(...)` for logging.
namespace magic_enum
{
	template <typename E, typename = std::enable_if_t<std::is_enum<E>::value>>
	constexpr std::string_view enum_name(E) noexcept
	{
		return std::string_view{"unknown"};
	}
}
