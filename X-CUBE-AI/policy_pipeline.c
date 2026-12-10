#include "policy_pipeline.h"
#include <string.h>

static void lock(PolicyPipeline *p) { if (p->lock) p->lock(); }
static void unlock(PolicyPipeline *p) { if (p->unlock) p->unlock(); }

static bool compatible(const PolicyPipeline *p, const PolicyDefinition *policy)
{
    if (!policy || !policy->model || !policy->model->init || !policy->model->run ||
        !p->history || !p->scratch || p->scratch == p->history || !p->action_bytes)
        return false;
    const CubeAi_ModelInfo *info = policy->model->info;
    const PolicyCodec *io = policy->codec;
    if (!io || !info || !io->encode || !io->decode || io->action_bytes != p->action_bytes ||
        io->input_count != info->input_count || io->output_count != info->output_count ||
        !io->inputs || !io->outputs || !info->input_bytes || !info->output_bytes) return false;
    for (size_t i = 0; i < io->input_count; ++i)
        if (!io->inputs[i].data || io->inputs[i].bytes != info->input_bytes[i]) return false;
    for (size_t i = 0; i < io->output_count; ++i)
        if (!io->outputs[i].data || io->outputs[i].bytes != info->output_bytes[i]) return false;
    return true;
}

static void invalidate_locked(PolicyPipeline *p)
{
    ++p->generation;
    p->has_history = false;
    if (p->history) memset(p->history, 0, p->action_bytes);
    if (p->publish) p->publish(NULL);
}

static void emergency_locked(PolicyPipeline *p)
{
    if (p->state == POLICY_EMERGENCY) return;
    p->state = POLICY_EMERGENCY;
    p->requested = NULL;
    invalidate_locked(p);
}

void Pipeline_EmergencyStop(PolicyPipeline *p)
{
    lock(p);
    emergency_locked(p);
    unlock(p);
}

bool Pipeline_ResetEmergency(PolicyPipeline *p)
{
    lock(p);
    bool accepted = p->state == POLICY_EMERGENCY;
    if (accepted) p->state = POLICY_INIT;
    unlock(p);
    return accepted;
}

void Pipeline_Init(PolicyPipeline *p)
{
    lock(p);
    const PolicyDefinition *policy = p->requested ? p->requested : p->active;
    uint32_t generation = p->generation;
    bool initialize = p->state == POLICY_INIT;
    unlock(p);
    if (!initialize) return;
    bool ok = compatible(p, policy) && policy->model->init() == CUBE_AI_OK;
    lock(p);
    if (p->state == POLICY_INIT && p->generation == generation &&
        (!p->requested || p->requested == policy)) {
        if (ok) {
            p->active = policy;
            p->requested = NULL;
            p->state = POLICY_STOP;
        } else {
            emergency_locked(p);
        }
    }
    unlock(p);
}

void Pipeline_SetRunning(PolicyPipeline *p, bool running)
{
    lock(p);
    if (running && p->state == POLICY_STOP) p->state = POLICY_RUNNING;
    if (!running && p->state == POLICY_RUNNING) {
        p->state = POLICY_STOP;
        invalidate_locked(p);
    }
    unlock(p);
}

bool Pipeline_Request(PolicyPipeline *p, const PolicyDefinition *policy)
{
    if (!compatible(p, policy)) return false;
    lock(p);
    bool accepted = p->state != POLICY_EMERGENCY;
    if (accepted) p->requested = policy;
    unlock(p);
    return accepted;
}

static bool live(PolicyPipeline *p, uint32_t generation)
{
    lock(p);
    bool result = p->state == POLICY_RUNNING && p->generation == generation;
    unlock(p);
    return result;
}

bool Pipeline_Step(PolicyPipeline *p, const void *observation)
{
    lock(p);
    if (p->state != POLICY_RUNNING || !observation) {
        unlock(p);
        return false;
    }
    const PolicyDefinition *policy = p->requested ? p->requested : p->active;
    const PolicyCodec *io = policy->codec;
    const uint32_t generation = p->generation;
    bool entering = !p->has_history || p->active != policy;
    bool change_model = p->active->model != policy->model;
    if (!entering) memcpy(p->scratch, p->history, p->action_bytes);
    unlock(p);

    if (entering) {
        memset(p->scratch, 0, p->action_bytes);
        if (io->reset_history) io->reset_history(p->scratch);
    }
    bool ok = !change_model || policy->model->init() == CUBE_AI_OK;
    if (ok && live(p, generation)) ok = io->encode(observation, p->scratch);
    if (ok && live(p, generation))
        ok = policy->model->run(io->inputs, io->input_count, io->outputs, io->output_count) == CUBE_AI_OK;
    if (ok && live(p, generation)) ok = io->decode(p->scratch);
    lock(p);
    bool current = p->state == POLICY_RUNNING && p->generation == generation;
    if (current && ok) {
        p->active = policy;
        if (p->requested == policy) p->requested = NULL;
        p->has_history = true;
        memcpy(p->history, p->scratch, p->action_bytes);
        if (p->publish) p->publish(p->history);
    } else if (current) {
        emergency_locked(p);
    }
    unlock(p);
    return current && ok;
}

const PolicyDefinition *Pipeline_Active(PolicyPipeline *p)
{
    lock(p);
    const PolicyDefinition *active = p->active;
    unlock(p);
    return active;
}

PolicyState Pipeline_State(PolicyPipeline *p)
{
    lock(p);
    PolicyState state = p->state;
    unlock(p);
    return state;
}

uint32_t Pipeline_Generation(PolicyPipeline *p)
{
    lock(p);
    uint32_t generation = p->generation;
    unlock(p);
    return generation;
}
