#include <iostream>
#include <atomic>
#include <thread>

#include <windows.h>

#include "engine/fish_engine.h"
#include "runtime/runtime_context.h"

#define KEY_PRESSED(VK_NONAME) ((GetAsyncKeyState(VK_NONAME) & 0x0001) ? 1 : 0)

int main() {
	runtime::RuntimeContext runtime;
	if (!runtime.initialize("config.ini")) {
		return 1;
	}

	std::cout << std::endl;
	engine::FishEngine fishEngine(runtime);

	if (runtime.config().is_pause) {
		// Tab/Esc are used by other apps, so background mode listens to F8/F9 instead.
		const bool background = runtime.config().background_input;
		const int pauseKey = background ? VK_F8 : VK_TAB;
		const int stopKey = background ? VK_F9 : VK_ESCAPE;
		std::cout << (background ? "Press F8 to pause/resume, F9 to stop" : "Press Tab to pause/resume, Esc to stop") << std::endl;
		std::atomic<bool> hotkeyStop{ false };
		std::thread hotkeyThread([&fishEngine, &hotkeyStop, pauseKey, stopKey]() {
			while (!hotkeyStop.load()) {
				if (KEY_PRESSED(pauseKey)) {
					fishEngine.togglePause();
					if (fishEngine.isPaused()) {
						std::cout << "Paused" << std::endl;
					} else {
						std::cout << "Resumed" << std::endl;
					}
				}

				if (KEY_PRESSED(stopKey)) {
					std::cout << "Stopping..." << std::endl;
					fishEngine.requestStop();
					break;
				}

				Sleep(120);
			}
		});

		fishEngine.runLoop();
		hotkeyStop.store(true);
		if (hotkeyThread.joinable()) {
			hotkeyThread.join();
		}
	} else {
		fishEngine.runLoop();
	}

	return 0;
}
