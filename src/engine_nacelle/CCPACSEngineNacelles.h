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

#include "generated/CPACSEngineNacelles.h"

namespace tigl {

class CCPACSEngineNacelles : public generated::CPACSEngineNacelles
{
public:
    TIGL_EXPORT CCPACSEngineNacelles(CCPACSEngine* parent, CTiglUIDManager* uidMgr);

    using generated::CPACSEngineNacelles::GetNacelles;
    using generated::CPACSEngineNacelles::GetNacelle;

    TIGL_EXPORT std::vector<std::unique_ptr<CCPACSEngineNacelleDefinition>>& GetNacelles() override;
    TIGL_EXPORT CCPACSEngineNacelleDefinition& GetNacelle(size_t index) override;
    TIGL_EXPORT CCPACSEngineNacelleDefinition& GetNacelle(const std::string& uid) override;
    TIGL_EXPORT CCPACSEngineNacelleDefinition& AddNacelle() override;
    TIGL_EXPORT void RemoveNacelle(CCPACSEngineNacelleDefinition& ref) override;

private:
    void InvalidateParent() const;
};

} // namespace tigl
