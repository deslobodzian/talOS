#pragma once

// Compatibility forwarding header for external packages (such as studio/review)
// that still include "studio/bridge/static_files.h". The canonical static-file
// library lives in //studio/http:static_files (studio/http/static_files.h).

#include "studio/http/static_files.h"

namespace studio {

using studio::http::BoundedFileResult;
using studio::http::BoundedFileStatus;
using studio::http::CacheControl;
using studio::http::Containment;
using studio::http::ContentHashed;
using studio::http::kImmutableCacheControl;
using studio::http::kLiveCacheControl;
using studio::http::kMaxStaticFileBytes;
using studio::http::kRevalidateCacheControl;
using studio::http::LinkedOut;
using studio::http::MimeType;
using studio::http::ReadBoundedRegularFile;
using studio::http::ReadBoundedRegularFileWithStatus;
using studio::http::ReadStaticFile;
using studio::http::StaticFileOptions;
using studio::http::StaticFileResult;

}  // namespace studio
