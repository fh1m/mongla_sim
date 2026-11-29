"""Named competition layouts and passive prop models in the legacy archive."""

ARCHIVE_PIN = 'f836cf73d64e94b5533a92309b80c11890f2017e'
ARCHIVE_PACKAGE = 'src/duburi_sim_worlds/'

COURSES = {
    'pool_empty': 'SAUVC pool without props',
    'robosub26_full': 'RoboSub 2026 full multi-task course',
    'robosub26_smoke': 'RoboSub pool without props',
    'rs_task_bins': 'RoboSub bins and approach marker',
    'rs_task_gate': 'RoboSub gate and exit marker',
    'rs_task_octagon': 'RoboSub octagon and resupply items',
    'rs_task_slalom': 'RoboSub slalom',
    'rs_task_torpedo': 'RoboSub survey/repair target board and pinger prop',
    'sauvc26_final': 'SAUVC 2026 final navigation, bump and target course',
    'sauvc26_qualification': 'SAUVC 2026 starting zone and qualification gate',
    'task_localization': 'SAUVC localization drill',
    'task_navigation': 'SAUVC navigation drill',
    'task_target_acquisition': 'SAUVC target acquisition drill',
}

PROPS = frozenset({
    'robosub_bins', 'robosub_gate', 'robosub_item_bandage', 'robosub_item_bolt', 'robosub_item_pill',
    'robosub_item_plug', 'robosub_octagon', 'robosub_path_marker', 'robosub_pinger',
    'robosub_resupply_table', 'robosub_slalom', 'robosub_torpedo_search_rescue',
    'robosub_torpedo_survey_repair', 'sauvc_ball', 'sauvc_drum_blue', 'sauvc_drum_red',
    'sauvc_drum_red_pinger', 'sauvc_final_gate', 'sauvc_flare_blue', 'sauvc_flare_red',
    'sauvc_flare_yellow', 'sauvc_golf_ball', 'sauvc_orange_flare', 'sauvc_qual_gate',
    'sauvc_starting_zone', 'sauvc_target_mat',
})
