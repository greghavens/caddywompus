// A new C++ add-in. The host calls `run` when it starts and `stop` when it stops.

#include <Core/CoreAll.h>

using namespace cw::core;

extern "C" bool run(const char* context)
{
    Ptr<Application> app = Application::get();
    if (!app)
        return false;
    app->log("The add-in started.");
    return true;
}

extern "C" bool stop(const char* context)
{
    Ptr<Application> app = Application::get();
    if (app)
        app->log("The add-in stopped.");
    return true;
}
