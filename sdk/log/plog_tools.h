#pragma once

#include <iostream>
#include <plog/Log.h>
#include <plog/Init.h>
#include <plog/Appenders/RollingFileAppender.h>
#include <plog/Formatters/TxtFormatter.h>

plog::Severity getLogLevelFromEnv(std::string level);
