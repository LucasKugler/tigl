/*
* Copyright (C) 2018 German Aerospace Center (DLR/SC)
*
* Created: 2018-11-16 Jan Kleinert <jan.kleinert@dlr.de>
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

#include <generated/CPACSEngineNacelle.h>
#include <generated/CPACSEnginePolarNacelleGeometry.h>
#include "tigl_internal.h"

#include <string>

#pragma once

namespace tigl
{
    class CTiglEngineNacelleBuilder
    {
    public:
        explicit CTiglEngineNacelleBuilder(const CCPACSEngineNacelle& nacelle);
        explicit CTiglEngineNacelleBuilder(const CCPACSEngineNacelle& nacelle, const CTiglTransformation& transformation);
        explicit CTiglEngineNacelleBuilder(const CCPACSEngineNacelle& nacelle, const std::string& shapeName);

        explicit CTiglEngineNacelleBuilder(const CCPACSEnginePolarNacelleGeometry& nacelle);
        explicit CTiglEngineNacelleBuilder(const CCPACSEnginePolarNacelleGeometry& nacelle, const CTiglTransformation& transformation);
        explicit CTiglEngineNacelleBuilder(const CCPACSEnginePolarNacelleGeometry& nacelle, const std::string& shapeName);

        TIGL_EXPORT operator PNamedShape();

        TIGL_EXPORT PNamedShape BuildShape();

    private:
        template <typename NacelleT>
        void Init(const NacelleT& nacelle, const CTiglTransformation* transformation, const std::string& shapeName)
        {
            m_fanCowl = &nacelle.GetFanCowl();
            m_coreCowl = nacelle.GetCoreCowl() ? &*nacelle.GetCoreCowl() : nullptr;
            m_centerCowl = nacelle.GetCenterCowl() ? &*nacelle.GetCenterCowl() : nullptr;
            m_transformation = transformation;
            m_shapeName = shapeName.empty() ? "engineNacelle" : shapeName;
        }

        const CCPACSNacelleCowl* m_fanCowl = nullptr;
        const CCPACSNacelleCowl* m_coreCowl = nullptr;
        const CCPACSNacelleCenterCowl* m_centerCowl = nullptr;
        CTiglTransformation const* m_transformation = nullptr;
        std::string m_shapeName;
    };

} //namespace tigl
