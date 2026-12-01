#include "document_internal.h"
#include <string.h>

static bool read_nodes(const cJSON *root, CoreStructuralModel *m) {
    const char *const keys[] = {"id", "x_m", "y_m"};
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "nodes");
    m->node_count = (size_t)cJSON_GetArraySize(array);
    for (size_t i = 0; i < m->node_count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(array, (int)i);
        CoreStructuralNode *item = &m->nodes[i];
        if (!ss_json_object(v, keys, sizeof(keys)/sizeof(keys[0])) ||
            !(ss_json_id(v, "id", item->id) && ss_json_number(v, "x_m", &item->x_m) && ss_json_number(v, "y_m", &item->y_m))) return false;
    }
    return true;
}

static bool read_materials(const cJSON *root, CoreStructuralModel *m) {
    const char *const keys[] = {"id", "youngs_modulus_pa", "poisson_ratio", "density_kg_m3", "allowable_tension_pa", "allowable_compression_pa", "allowable_shear_pa", "orthotropic"};
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "materials");
    m->material_count = (size_t)cJSON_GetArraySize(array);
    for (size_t i = 0; i < m->material_count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(array, (int)i);
        CoreStructuralMaterial *item = &m->materials[i];
        if (!ss_json_optional_object(v, keys, 7, sizeof(keys)/sizeof(keys[0])) ||
            !(ss_json_id(v, "id", item->id) && ss_json_number(v, "youngs_modulus_pa", &item->youngs_modulus_pa) && ss_json_number(v, "poisson_ratio", &item->poisson_ratio) && ss_json_number(v, "density_kg_m3", &item->density_kg_m3) && ss_json_number(v, "allowable_tension_pa", &item->allowable_tension_pa) && ss_json_number(v, "allowable_compression_pa", &item->allowable_compression_pa) && ss_json_number(v, "allowable_shear_pa", &item->allowable_shear_pa))) return false;
        if(!ss_json_orthotropic(v,item))return false;
    }
    return true;
}

static bool read_sections(const cJSON *root, CoreStructuralModel *m) {
    const char *const keys[] = {"id", "width_m", "height_m"};
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "sections");
    m->section_count = (size_t)cJSON_GetArraySize(array);
    for (size_t i = 0; i < m->section_count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(array, (int)i);
        CoreStructuralSection *item = &m->sections[i];
        if (!ss_json_object(v, keys, sizeof(keys)/sizeof(keys[0])) ||
            !(ss_json_id(v, "id", item->id) && ss_json_number(v, "width_m", &item->width_m) && ss_json_number(v, "height_m", &item->height_m))) return false;
    }
    return true;
}

static bool read_members(const cJSON *root, CoreStructuralModel *m) {
    const char *const keys[] = {"id", "node_a", "node_b", "material", "section", "release_a", "release_b", "deflection_limit_m"};
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "members");
    m->member_count = (size_t)cJSON_GetArraySize(array);
    for (size_t i = 0; i < m->member_count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(array, (int)i);
        CoreStructuralMember *item = &m->members[i];
        if (!ss_json_optional_object(v, keys, 7, sizeof(keys)/sizeof(keys[0])) ||
            !(ss_json_id(v, "id", item->id) && ss_json_id(v, "node_a", item->node_a) && ss_json_id(v, "node_b", item->node_b) && ss_json_id(v, "material", item->material) && ss_json_id(v, "section", item->section) && cJSON_IsBool(cJSON_GetObjectItemCaseSensitive(v, "release_a")) && cJSON_IsBool(cJSON_GetObjectItemCaseSensitive(v, "release_b")))) return false;
        if (cJSON_GetObjectItemCaseSensitive(v,"deflection_limit_m") && !ss_json_number(v,"deflection_limit_m",&item->deflection_limit_m)) return false;
        item->release_a = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(v, "release_a"));
        item->release_b = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(v, "release_b"));
    }
    return true;
}

static bool read_panels(const cJSON *root, CoreStructuralModel *m) {
    const char *const keys[] = {"id", "nodes", "material", "thickness_m", "divisions_x", "divisions_y", "material_angle_rad", "displacement_limit_m", "displacement_reference_region"};
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "panels");
    m->panel_count = (size_t)cJSON_GetArraySize(array);
    for (size_t i = 0; i < m->panel_count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(array, (int)i);
        CoreStructuralPanel *item = &m->panels[i];
        if (!ss_json_optional_object(v, keys, 4, sizeof(keys)/sizeof(keys[0])) ||
            !(ss_json_id(v, "id", item->id) && ss_json_id(v, "material", item->material) && ss_json_number(v, "thickness_m", &item->thickness_m))) return false;
        if(!ss_json_panel_controls(v,item))return false;
        const cJSON *nodes = cJSON_GetObjectItemCaseSensitive(v, "nodes");
        if (!cJSON_IsArray(nodes) || cJSON_GetArraySize(nodes) != 4) return false;
        for (int k = 0; k < 4; ++k) {
            const cJSON *node = cJSON_GetArrayItem(nodes, k);
            if (!cJSON_IsString(node) || !node->valuestring || !node->valuestring[0] || strlen(node->valuestring) >= CORE_STRUCTURAL_ID_CAPACITY) return false;
            memcpy(item->nodes[k], node->valuestring, strlen(node->valuestring) + 1);
        }
    }
    return true;
}

static bool read_supports(const cJSON *root, CoreStructuralModel *m) {
    const char *const keys[] = {"id", "node", "dof_mask"};
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "supports");
    m->support_count = (size_t)cJSON_GetArraySize(array);
    for (size_t i = 0; i < m->support_count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(array, (int)i);
        CoreStructuralSupport *item = &m->supports[i];
        if (!ss_json_object(v, keys, sizeof(keys)/sizeof(keys[0])) ||
            !(ss_json_id(v, "id", item->id) && ss_json_id(v, "node", item->node) && ss_json_mask(v, &item->dof_mask))) return false;
    }
    return true;
}

static bool read_connections(const cJSON *root, CoreStructuralModel *m) {
    const char *const keys[] = {"id", "node_a", "node_b", "kind", "dof_mask", "stiffness", "force_limits"};
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "connections");
    m->connection_count = (size_t)cJSON_GetArraySize(array);
    for (size_t i = 0; i < m->connection_count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(array, (int)i);
        CoreStructuralConnection *item = &m->connections[i];
        if (!ss_json_optional_object(v, keys, 6, sizeof(keys)/sizeof(keys[0])) ||
            !(ss_json_id(v, "id", item->id) && ss_json_id(v, "node_a", item->node_a) && ss_json_id(v, "node_b", item->node_b) && ss_json_mask(v, &item->dof_mask) && ss_json_vector(v, "stiffness", item->stiffness, 6))) return false;
        if (cJSON_GetObjectItemCaseSensitive(v,"force_limits") && !ss_json_vector(v,"force_limits",item->force_limits,3)) return false;
        char kind[CORE_STRUCTURAL_ID_CAPACITY];
        if (!ss_json_id(v, "kind", kind)) return false;
        if (strcmp(kind, "rigid") == 0) item->kind = CORE_STRUCTURAL_RIGID;
        else if (strcmp(kind, "pinned") == 0) item->kind = CORE_STRUCTURAL_PINNED;
        else if (strcmp(kind, "released") == 0) item->kind = CORE_STRUCTURAL_RELEASED;
        else if (strcmp(kind, "elastic") == 0) item->kind = CORE_STRUCTURAL_ELASTIC;
        else return false;
    }
    return true;
}

static bool read_loads(const cJSON *root, CoreStructuralModel *m) {
    const char *const keys[] = {"id", "target", "kind", "components", "pressure_pa", "edge_basis", "patch"};
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "loads");
    m->load_count = (size_t)cJSON_GetArraySize(array);
    for (size_t i = 0; i < m->load_count; ++i) {
        const cJSON *v = cJSON_GetArrayItem(array, (int)i);
        CoreStructuralLoad *item = &m->loads[i];
        if (!ss_json_optional_object(v, keys, 5, sizeof(keys)/sizeof(keys[0])) ||
            !(ss_json_id(v, "id", item->id) && ss_json_id(v, "target", item->target) && ss_json_vector(v, "components", item->components, 6) && ss_json_number(v, "pressure_pa", &item->pressure_pa))) return false;
        if(!ss_json_optional_bool(v,"edge_basis",&item->edge_basis))return false;
        if(cJSON_GetObjectItemCaseSensitive(v,"patch")){item->has_patch=true;if(!ss_json_vector(v,"patch",item->patch,4))return false;}
        char kind[CORE_STRUCTURAL_ID_CAPACITY];
        if (!ss_json_id(v, "kind", kind)) return false;
        if (strcmp(kind, "nodal") == 0) item->kind = CORE_STRUCTURAL_NODAL;
        else if (strcmp(kind, "pressure") == 0) item->kind = CORE_STRUCTURAL_PRESSURE;
        else if (strcmp(kind, "uniform_global") == 0) item->kind = CORE_STRUCTURAL_UNIFORM_GLOBAL;
        else if (strcmp(kind, "uniform_local") == 0) item->kind = CORE_STRUCTURAL_UNIFORM_LOCAL;
        else if (!strcmp(kind,"edge_line")) item->kind=CORE_STRUCTURAL_EDGE_LINE;
        else if (!strcmp(kind,"edge_traction")) item->kind=CORE_STRUCTURAL_EDGE_TRACTION;
        else if (!strcmp(kind,"region_resultant")) item->kind=CORE_STRUCTURAL_REGION_RESULTANT;
        else return false;
    }
    return true;
}

bool ss_json_records(const cJSON *root, CoreStructuralModel *m) {
    return read_nodes(root, m) &&
           read_materials(root, m) &&
           read_sections(root, m) &&
           read_members(root, m) &&
           read_panels(root, m) &&
           read_supports(root, m) &&
           read_connections(root, m) &&
           read_loads(root, m) && ss_json_membrane_records(root,m);
}
