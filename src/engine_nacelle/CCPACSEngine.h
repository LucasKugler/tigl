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

#pragma once

#include "generated/CPACSEngine.h"

namespace tigl {

class CCPACSEngine : public generated::CPACSEngine
{
public:
    TIGL_EXPORT CCPACSEngine(CCPACSEngines* parent, CTiglUIDManager* uidMgr);

    TIGL_EXPORT void SetUID(const std::string& value) override;

    using generated::CPACSEngine::GetNacelle;
    using generated::CPACSEngine::GetNacelles;
    using generated::CPACSEngine::GetDefaultNacelle;

    TIGL_EXPORT boost::optional<CCPACSEngineNacelle>& GetNacelle() override;
    TIGL_EXPORT boost::optional<CCPACSEngineNacelles>& GetNacelles() override;
    TIGL_EXPORT boost::optional<CCPACSEngineNacelleSelection>& GetDefaultNacelle() override;

    TIGL_EXPORT CCPACSEngineNacelle& GetNacelle(CreateIfNotExistsTag) override;
    TIGL_EXPORT void RemoveNacelle() override;
    TIGL_EXPORT CCPACSEngineNacelles& GetNacelles(CreateIfNotExistsTag) override;
    TIGL_EXPORT void RemoveNacelles() override;
    TIGL_EXPORT CCPACSEngineNacelleSelection& GetDefaultNacelle(CreateIfNotExistsTag) override;
    TIGL_EXPORT void RemoveDefaultNacelle() override;

private:
    void InvalidateGeometry() const;
    void InvalidateImpl(const boost::optional<std::string>& source) const override;
};

} // namespace tigl
