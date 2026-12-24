/*
* Copyright (C) 2026 German Aerospace Center (DLR/SC)
*
* Licensed under the Apache License, Version 2.0 (the "License");
* you may not use this file except in compliance with the License.
* You may obtain a copy of the License at
*
*     http://www.apache.org/licenses/LICENSE-2.0
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*/

#include "CCPACSEngines.h"

#include "CCPACSEngine.h"

namespace tigl {

CCPACSEngines::CCPACSEngines(CCPACSVehicles* parent, CTiglUIDManager* uidMgr)
    : generated::CPACSEngines(parent, uidMgr)
{
}

std::vector<std::unique_ptr<CCPACSEngine>>& CCPACSEngines::GetEngines()
{
    InvalidateEngines();
    return generated::CPACSEngines::GetEngines();
}

CCPACSEngine& CCPACSEngines::GetEngine(size_t index)
{
    InvalidateEngines();
    return generated::CPACSEngines::GetEngine(index);
}

CCPACSEngine& CCPACSEngines::GetEngine(const std::string& uid)
{
    InvalidateEngines();
    return generated::CPACSEngines::GetEngine(uid);
}

CCPACSEngine& CCPACSEngines::AddEngine()
{
    CCPACSEngine& engine = generated::CPACSEngines::AddEngine();
    InvalidateEngines();
    return engine;
}

void CCPACSEngines::RemoveEngine(CCPACSEngine& ref)
{
    if (m_uidMgr) {
        // Invalidate while the old engine's UID references are still alive.
        ref.Invalidate();
    }
    generated::CPACSEngines::RemoveEngine(ref);
    InvalidateEngines();
}

void CCPACSEngines::InvalidateEngines() const
{
    if (!m_uidMgr) {
        return;
    }
    for (const auto& engine : m_engines) {
        engine->Invalidate();
    }
}

} // namespace tigl
