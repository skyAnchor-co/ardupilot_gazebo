#pragma once

#include "SaRadar.hpp"


namespace sa
{

class SaAnchor : public SaRadar
{
public:
    SaAnchor(int id);

private:
    int id;
};

} // namespace sa
