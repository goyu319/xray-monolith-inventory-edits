// Generated from measured 30 fps lookahead plant tags. Authored seconds, left=0/right=1.

static constexpr StumblePlant stumble_plants_fall_back[] = {
    {12.0f / 30.0f, 1},
};

static constexpr StumblePlant stumble_plants_fall_forward[] = {
    {15.0f / 30.0f, 0},
};

static constexpr StumblePlant stumble_plants_right[] = {
    {8.0f / 30.0f, 0},
};

static constexpr StumblePlant stumble_plants_stumble_back[] = {
    {14.0f / 30.0f, 1},
};

static constexpr StumblePlant stumble_plants_trip[] = {
    {8.0f / 30.0f, 0},
};

static constexpr StumblePlant stumble_plants_inertion_front_0[] = {
    {9.0f / 30.0f, 0},
};

static constexpr StumblePlant stumble_plants_shortgun_front_3[] = {
    {9.0f / 30.0f, 1},
};

static constexpr StumblePlant stumble_plants_shortgun_front_4[] = {
    {14.0f / 30.0f, 1},
};

static constexpr StumblePlant stumble_plants_sniper_body_back_3[] = {
    {13.0f / 30.0f, 1},
};

constexpr StumblePlantTrack stumble_plant_tracks[] = {
    {"painter_death_fall_back", stumble_plants_fall_back, sizeof(stumble_plants_fall_back) / sizeof(stumble_plants_fall_back[0])},
    {"painter_death_fall_forward", stumble_plants_fall_forward, sizeof(stumble_plants_fall_forward) / sizeof(stumble_plants_fall_forward[0])},
    {"painter_death_left", nullptr, 0},
    {"painter_death_rifle_back", nullptr, 0},
    {"painter_death_right", stumble_plants_right, sizeof(stumble_plants_right) / sizeof(stumble_plants_right[0])},
    {"painter_death_shoulder_fall", nullptr, 0},
    {"painter_death_stumble_back", stumble_plants_stumble_back, sizeof(stumble_plants_stumble_back) / sizeof(stumble_plants_stumble_back[0])},
    {"painter_death_trip", stumble_plants_trip, sizeof(stumble_plants_trip) / sizeof(stumble_plants_trip[0])},
    {"ragdoll_headshot_left_3", nullptr, 0},
    {"ragdoll_headshot_right_3", nullptr, 0},
    {"ragdoll_inertion_front_0", stumble_plants_inertion_front_0, sizeof(stumble_plants_inertion_front_0) / sizeof(stumble_plants_inertion_front_0[0])},
    {"ragdoll_inertion_front_1", nullptr, 0},
    {"ragdoll_inertion_front_2", nullptr, 0},
    {"ragdoll_inertion_front_3", nullptr, 0},
    {"ragdoll_shortgun_back_2", nullptr, 0},
    {"ragdoll_shortgun_front_3", stumble_plants_shortgun_front_3, sizeof(stumble_plants_shortgun_front_3) / sizeof(stumble_plants_shortgun_front_3[0])},
    {"ragdoll_shortgun_front_4", stumble_plants_shortgun_front_4, sizeof(stumble_plants_shortgun_front_4) / sizeof(stumble_plants_shortgun_front_4[0])},
    {"ragdoll_shortgun_left_1", nullptr, 0},
    {"ragdoll_shortgun_right_0", nullptr, 0},
    {"ragdoll_sniper_body_back_3", stumble_plants_sniper_body_back_3, sizeof(stumble_plants_sniper_body_back_3) / sizeof(stumble_plants_sniper_body_back_3[0])},
};
