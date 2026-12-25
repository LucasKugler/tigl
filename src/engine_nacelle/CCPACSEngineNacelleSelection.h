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

#include "generated/CPACSEngineNacelleSelection.h"

namespace tigl {

class CCPACSEngineNacelleSelection : public generated::CPACSEngineNacelleSelection
{
public:
    TIGL_EXPORT CCPACSEngineNacelleSelection(CCPACSEngine* parent, CTiglUIDManager* uidMgr);
    TIGL_EXPORT CCPACSEngineNacelleSelection(CCPACSEnginePosition* parent, CTiglUIDManager* uidMgr);

    TIGL_EXPORT void SetNacelleUID_choice1(const boost::optional<std::string>& value) override;

    using generated::CPACSEngineNacelleSelection::GetPolarNacelle_choice2;
    using generated::CPACSEngineNacelleSelection::GetMultiSectionNacelle_choice3;

    TIGL_EXPORT boost::optional<CCPACSEnginePolarNacelleGeometry>& GetPolarNacelle_choice2() override;
    TIGL_EXPORT boost::optional<CCPACSEngineMultiSectionNacelleGeometry>& GetMultiSectionNacelle_choice3() override;

    TIGL_EXPORT CCPACSEnginePolarNacelleGeometry& GetPolarNacelle_choice2(CreateIfNotExistsTag) override;
    TIGL_EXPORT void RemovePolarNacelle_choice2() override;
    TIGL_EXPORT CCPACSEngineMultiSectionNacelleGeometry& GetMultiSectionNacelle_choice3(CreateIfNotExistsTag) override;
    TIGL_EXPORT void RemoveMultiSectionNacelle_choice3() override;

private:
    void InvalidateParent() const;
};

} // namespace tigl
