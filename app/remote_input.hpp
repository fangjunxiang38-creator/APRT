// remote_input.hpp
#pragma once

#include "status.hpp"
#include "types.hpp"

namespace robot::remote_input
{
pnxtypes::status init();
void update(Remote& remote);

} // namespace robot::remote_input