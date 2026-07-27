#include "app/App.h"
#include "common/Logger.h"

#include <atomic>
#include <csignal>
#include <iostream>
#include <string>

namespace
{
    std::atomic<app::App *> g_app{nullptr};

    void SignalHandler(int signum)
    {
        common::Logger::Warn("Main", "signal",
                             "received signal " + std::to_string(signum));
        app::App *app = g_app.load();
        if (app != nullptr)
        {
            app->RequestStop();
        }
    }
} // namespace

int main()
{
    std::signal(SIGINT, SignalHandler);
    std::signal(SIGTERM, SignalHandler);

    common::Config config;
    app::App application(config);
    g_app = &application;

    if (!application.Init())
    {
        common::Logger::Fatal("Main", "init", "application initialization failed");
        g_app = nullptr;
        return 1;
    }

    if (!application.Start())
    {
        common::Logger::Fatal("Main", "start", "application start failed");
        g_app = nullptr;
        return 1;
    }

    application.Wait();
    g_app = nullptr;

    common::Logger::Info("Main", "exit", "application stopped");
    return 0;
}
