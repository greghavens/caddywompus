// A new C++ script. The host calls `run` once when the script starts.

#include <Core/CoreAll.h>

using namespace cw::core;

extern "C" bool run(const char* context)
{
    Ptr<Application> app = Application::get();
    if (!app)
        return false;
    Ptr<UserInterface> ui = app->userInterface();
    if (ui)
        ui->messageBox("Hello from a new C++ script.");
    return true;
}
