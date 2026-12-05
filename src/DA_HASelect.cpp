#include <DebugLog.h>

#include "DA_HASelect.h"

#include <Streaming.h>
//  DA_HASelect(const char *uniqueId, const Preferences *prefMgr, char *name = nullptr)
//     : HASelect(uniqueId)
DA_HASelect::DA_HASelect(const char *uniqueId, Preferences *prefMgr, const char *name)
    : HASelect(uniqueId)
{
    if (name != nullptr)
    {
        setName(name);
    }
    else{
        setName(uniqueId);
    }
    if (prefMgr != nullptr)
    {
        preferences = prefMgr;
    }
}

// bool DA_HASelect::persist()
// {
//     HASelect::getName();
//     HASelect::uniqueId;

//     return false;
// }

// int8_t DA_HASelect::load()
// {

//     return -1;
// }

void DA_HASelect::setOptions(const char *options)
{
    optionsString = options;            // Store for reference (optional)
    maxOptions = countOptions(options); // Count options
    HASelect::setOptions(options);      // Set options in base class
}

uint8_t DA_HASelect::countOptions(const char *options)
{

    if (!options || !*options)
        return 0; // Empty string check

    uint8_t count = 1; // At least one option if non-empty
    for (const char *p = options; *p; ++p)
    {
        if (*p == ';')
        {
            ++count; // Count commas to determine number of options
        }
    }
    return count;
}

uint8_t DA_HASelect::getMaxOptions()
{
    return maxOptions; // Return the number of options
}

bool DA_HASelect::persist(int8_t index)
{
    if (preferences == nullptr)
    {
        return false;
    }

    if (index >= 0 && index < maxOptions)
    {
        preferences->putUShort(getName(), index);
        LOG_TRACE("Persisted index", index, "for select", getName());
        return true;
    }
    else
    {
        return false; // Invalid index
    }
}
int8_t DA_HASelect::load()
{

    int16_t index = preferences->getUShort(getName(), 0);

    if (index >= 0 && index < maxOptions)
    {

        setState(index, false);
        setCurrentState(int8_t(index));
        LOG_TRACE("Loaded index", index, "for select", getName(), "recall state:", getCurrentState());
        
        return index;
    }

    return -1;
}