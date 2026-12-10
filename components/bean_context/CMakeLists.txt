idf_component_register(
    SRCS "bean_context.c" "config_rules.c" "config_file.c"
    INCLUDE_DIRS "include"
    REQUIRES "cjson"
    EMBED_FILES "default.json"
)
