#pragma once

#include <string>

namespace user_common_team {

class TimeUtils {
public:
    static std::string generate_iso_timestamp();
    static std::string generate_folder_timestamp();
};

} // namespace user_common_team
