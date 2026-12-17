// Copyright (c) 2011, Willow Garage, Inc.
// Copyright (c) 2017, Open Source Robotics Foundation, Inc.
// Copyright (c) 2017, Bosch Software Innovations GmbH.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


#include "rviz_rendering/render_system.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <OgreRenderWindow.h>
#include <OgreLogManager.h>
#include <OgreMaterialManager.h>
#include <OgreMeshManager.h>
#include <OgreTechnique.h>
#include <RTShaderSystem/OgreShaderGenerator.h>  // NOLINT: cpplint include-order is confused by Ogre's subdirectory layout

#include <QString>  // NOLINT: cpplint is unable to handle the include order here

#include "ament_index_cpp/get_resource.hpp"
#include "ament_index_cpp/get_resources.hpp"
#include "rviz_rendering/material_manager.hpp"
#include "rviz_rendering/logging.hpp"
#include "rviz_rendering/resource_config.hpp"

#include "string_helper.hpp"

namespace rviz_rendering
{

RenderSystem * RenderSystem::instance_ = nullptr;
int RenderSystem::force_gl_version_ = 0;
bool RenderSystem::force_no_stereo_ = false;

// Disable anti aliasing on Windows for now,
// since it breaks rendering as soon as two render windows are visible
// TODO(greimela): Investigate why anti aliasing breaks rendering on Windows
#ifndef _WIN32
bool RenderSystem::use_anti_aliasing_ = true;
#else
bool RenderSystem::use_anti_aliasing_ = false;
#endif

RenderSystem *
RenderSystem::get()
{
  if (instance_ == 0) {
    instance_ = new RenderSystem();
  }
  return instance_;
}

Ogre::Root *
RenderSystem::getOgreRoot()
{
  return ogre_root_;
}

void RenderSystem::Destroy()
{
  OGRE_DELETE this->ogre_overlay_system_;
  this->ogre_overlay_system_ = nullptr;
  if (this->ogre_root_) {
    try {
      // TODO(anyone): do we need to catch segfault on delete?
      OGRE_DELETE this->ogre_root_;
    } catch (...) {
    }
    this->ogre_root_ = nullptr;
  }
  delete this->ogre_logging;

#if __linux__
  if (this->dummyDisplay) {
    Display * x11Display = static_cast<Display *>(this->dummyDisplay);
    XDestroyWindow(x11Display, this->dummy_window_id_);
    XCloseDisplay(x11Display);
    this->dummyDisplay = nullptr;
  }
#endif
  instance_ = 0;
}

RenderSystem::~RenderSystem()
{
  this->Destroy();
}

int
RenderSystem::getGlVersion()
{
  return gl_version_;
}

int
RenderSystem::getGlslVersion()
{
  return glsl_version_;
}

void
RenderSystem::forceGlVersion(int version)
{
  force_gl_version_ = version;
  RVIZ_RENDERING_LOG_INFO_STREAM("Forcing OpenGl version " << version / 100.0 << ".");
}

void
RenderSystem::disableAntiAliasing()
{
  use_anti_aliasing_ = false;
  RVIZ_RENDERING_LOG_INFO("Disabling Anti-Aliasing");
}

bool
RenderSystem::isStereoSupported()
{
  return stereo_supported_;
}

void
RenderSystem::forceNoStereo()
{
  force_no_stereo_ = true;
  RVIZ_RENDERING_LOG_INFO("Forcing Stereo OFF");
}

namespace
{

#if defined(__APPLE__)
enum class SelectedRenderSystem
{
  GL3Plus,
  Metal,
};

SelectedRenderSystem getSelectedRenderSystem()
{
  static const SelectedRenderSystem selected = []() {
    const char * env = std::getenv("RVIZ_OGRE_RENDER_SYSTEM");
    if (env && *env != '\0') {
      std::string value(env);
      std::transform(
        value.begin(), value.end(), value.begin(),
        [](unsigned char c) {return static_cast<char>(std::tolower(c));});
      if (value == "metal") {
        return SelectedRenderSystem::Metal;
      }
      if (value == "gl3plus" || value == "opengl3+" || value == "opengl 3+") {
        return SelectedRenderSystem::GL3Plus;
      }
      RVIZ_RENDERING_LOG_WARNING_STREAM(
        "Unknown RVIZ_OGRE_RENDER_SYSTEM='" << env <<
        "' (expected 'gl3plus' or 'metal'); defaulting to 'gl3plus'.");
    }
    return SelectedRenderSystem::GL3Plus;
  }();
  return selected;
}

bool useMetalRenderSystem()
{
  return getSelectedRenderSystem() == SelectedRenderSystem::Metal;
}
#else
bool useMetalRenderSystem()
{
  return false;
}
#endif

// Resolves MSN_SHADERGEN scheme lookups for FFP-only materials by asking the
// RTShaderSystem to synthesize a shader-based technique from the Default
// technique. Ogre 14's legacy GL FFP path does not produce lit output for
// runtime-created materials, so every shaded material needs this fallback.
class RvizShaderSchemeResolver : public Ogre::MaterialManager::Listener
{
public:
  Ogre::Technique * handleSchemeNotFound(
    uint16_t, const Ogre::String & scheme_name,
    Ogre::Material * original_material, uint16_t,
    const Ogre::Renderable *) override
  {
    RVIZ_RENDERING_LOG_DEBUG("handleSchemeNotFound: "+scheme_name+"::"+original_material->getName());
    auto * generator = Ogre::RTShader::ShaderGenerator::getSingletonPtr();
    if (!generator) return nullptr;
    if (generator->createShaderBasedTechnique(*original_material, Ogre::MSN_DEFAULT, scheme_name)) {
      RVIZ_RENDERING_LOG_DEBUG("handleSchemeNotFound: generator");
      generator->validateMaterial(scheme_name, original_material->getName(), original_material->getGroup());
      for (auto * tech : original_material->getTechniques()) {
        if (tech->getSchemeName() == scheme_name) {
          RVIZ_RENDERING_LOG_DEBUG("handleSchemeNotFound: success");
          return tech;
        }
      }
    }
    if (original_material->getNumTechniques() > 0) {
      RVIZ_RENDERING_LOG_DEBUG("handleSchemeNotFound: fallback");
      generator->validateMaterial(scheme_name, original_material->getName(), original_material->getGroup());
      RVIZ_RENDERING_LOG_DEBUG("handleSchemeNotFound: defaulting");
      return original_material->getTechnique(0);
    }
    RVIZ_RENDERING_LOG_WARNING("handleSchemeNotFound: failure");
    return nullptr;
  }
};
}  // namespace

RenderSystem::RenderSystem()
: dummy_window_id_(0), ogre_overlay_system_(nullptr), stereo_supported_(false)
{
  this->ogre_logging = rviz_rendering::OgreLogging::get();
  this->ogre_logging->configureLogging();

  setResourceDirectory();
  setPluginDirectory();
  setupDummyWindowId();
  ogre_root_ = new Ogre::Root(get_resource_directory() + "/ogre_media/plugins.cfg");
  ogre_overlay_system_ = new Ogre::OverlaySystem();
  loadOgrePlugins();
  setupRenderSystem();
  ogre_root_->initialise(false);
#ifdef __APPLE__
  gl_version_ = 450;
  glsl_version_ = 450;
  RVIZ_RENDERING_LOG_INFO("macOS: Skipping dummy window");
#else
  makeRenderWindow(dummy_window_id_, 1, 1);
  detectGlVersion();
  setupResources();
  Ogre::ResourceGroupManager::getSingleton().initialiseAllResourceGroups();
  setupShaderGenerator();
#endif
}

void
RenderSystem::setupShaderGenerator()
{
  // RTShaderSystem needs access to its shader template library (shipped with
  // Ogre's Media/ directory) and to the Main include dir for OgreUnifiedShader.h.
  // Register those into the OgreInternal group before initializing the generator.
  auto result = ament_index_cpp::get_resource("packages", "rviz_ogre_vendor");
  if (result.resourcePath) {
#ifdef __APPLE__
    const std::filesystem::path ogre_media =
      result.resourcePath.value() / "opt" / "rviz_ogre_vendor" / "Media";
#else    
    const std::filesystem::path ogre_media =
      result.resourcePath.value() / "opt" / "rviz_ogre_vendor" / "share" / "OGRE-14.5" / "Media";
#endif    
    const std::string group =
      Ogre::ResourceGroupManager::INTERNAL_RESOURCE_GROUP_NAME;
    auto & rgm = Ogre::ResourceGroupManager::getSingleton();
    rgm.addResourceLocation((ogre_media / "RTShaderLib").string(), "FileSystem", group);
    rgm.addResourceLocation((ogre_media / "Main").string(), "FileSystem", group);
    rgm.initialiseResourceGroup(group);
  }

  if (!Ogre::RTShader::ShaderGenerator::initialize()) {
    RVIZ_RENDERING_LOG_ERROR("Failed to initialize Ogre RTShaderSystem");
    return;
  }

  const auto& sceneManagers = ogre_root_->getSceneManagers();
  for (const auto& it : sceneManagers) {
    Ogre::SceneManager* sm = it.second;
    Ogre::RTShader::ShaderGenerator::getSingleton().addSceneManager(sm);
    RVIZ_RENDERING_LOG_INFO_STREAM("Added SceneManager: " << sm->getName() << " of type " << sm->getTypeName());
  }
  if (!useMetalRenderSystem()) {
    static RvizShaderSchemeResolver scheme_resolver;
    Ogre::MaterialManager::getSingleton().addListener(&scheme_resolver);
    Ogre::MaterialManager::getSingleton().setActiveScheme(
      Ogre::RTShader::ShaderGenerator::DEFAULT_SCHEME_NAME);
  }
}

void
RenderSystem::prepareOverlays(Ogre::SceneManager * scene_manager)
{
  if (ogre_overlay_system_) {
    scene_manager->addRenderQueueListener(ogre_overlay_system_);
  }
}

void
RenderSystem::setupDummyWindowId()
{
  this->dummy_window_id_ = 0;
#ifdef __linux__
  this->dummyDisplay = XOpenDisplay(nullptr);
  if (!this->dummyDisplay) {
    std::cerr << "Unable to open display: " << XDisplayName(nullptr) << std::endl;
    return;
  }
  Display * x11Display = static_cast<Display *>(this->dummyDisplay);

  int screen = DefaultScreen(x11Display);

  this->dummy_window_id_ = XCreateSimpleWindow(
    x11Display, RootWindow(x11Display, screen), 0, 0, 1, 1, 0, 0, 0);

  // Ensure the server has processed the window creation before Ogre
  // (on a separate display connection) queries the window.
  XSync(x11Display, False);
#endif
}

void
RenderSystem::loadOgrePlugins()
{
  std::filesystem::path plugin_prefix = get_ogre_plugin_directory();
#if defined _WIN32 && !NDEBUG
  ogre_root_->loadPlugin((plugin_prefix / "RenderSystem_GL_d").string());
#elif defined __APPLE__
  if (useMetalRenderSystem()) {
    ogre_root_->loadPlugin((plugin_prefix / "RenderSystem_Metal").string());
  } else {
    ogre_root_->loadPlugin((plugin_prefix / "RenderSystem_GL3Plus").string());
  }
#else
  ogre_root_->loadPlugin((plugin_prefix / "RenderSystem_GL").string());
#endif
  ogre_root_->loadPlugin((plugin_prefix / "Codec_STBI").string());
}

void
RenderSystem::detectGlVersion()
{
  if (force_gl_version_) {
    gl_version_ = force_gl_version_;
  } else {
    Ogre::RenderSystem * renderSys = ogre_root_->getRenderSystem();
    const Ogre::RenderSystemCapabilities * caps = renderSys->getCapabilities();
    int major = caps->getDriverVersion().major;
    int minor = caps->getDriverVersion().minor;
    gl_version_ = major * 100 + minor * 10;
  }

  switch (gl_version_) {
    case 200:
      glsl_version_ = 110;
      break;
    case 210:
      glsl_version_ = 120;
      break;
    case 300:
      glsl_version_ = 130;
      break;
    case 310:
      glsl_version_ = 140;
      break;
    case 320:
      glsl_version_ = 150;
      break;
    default:
      if (gl_version_ > 320) {
        glsl_version_ = gl_version_;
      } else {
        glsl_version_ = 0;
      }
      break;
  }
  RVIZ_RENDERING_LOG_INFO_STREAM(
    "OpenGl version: " << gl_version_ / 100.0 << " (GLSL " << glsl_version_ / 100.0 << ")"
  );
}

void
RenderSystem::setupRenderSystem()
{
  Ogre::RenderSystem * render_system;

  // Look for the OpenGL one, which we require.
  render_system = nullptr;
  std::string renderers_msg =
    "Available Renderers(" + std::to_string(ogre_root_->getAvailableRenderers().size()) + "): ";
  for (const auto renderer : ogre_root_->getAvailableRenderers()) {
    renderers_msg += renderer->getName() + ",";
  }
  RVIZ_RENDERING_LOG_DEBUG(renderers_msg.substr(0, renderers_msg.length() - 1));
  std::vector<std::string> preferred_renderer_list = {
#if defined __APPLE__
    useMetalRenderSystem() ? "Metal" : "OpenGL 3+",
#else
    "OpenGL",
#endif
  };
  for (auto renderer_token : preferred_renderer_list) {
    for (const auto renderer : ogre_root_->getAvailableRenderers()) {
      if (renderer->getName().find(renderer_token) != Ogre::String::npos) {
        render_system = renderer;
        break;
      }
    }
  }

  if (render_system == nullptr) {
    throw std::runtime_error("Could not find the requested Ogre rendering subsystem!");
  }

  RVIZ_RENDERING_LOG_INFO_STREAM("Using Ogre RenderSystem: " << render_system->getName());

  // We operate in windowed mode by default.
  render_system->setConfigOption("Full Screen", "No");

  // Set the Full Screen Anti-Aliasing factor.
  if (use_anti_aliasing_) {
    render_system->setConfigOption("FSAA", "4");
  }

  ogre_root_->setRenderSystem(render_system);
}

void
RenderSystem::setResourceDirectory()
{
  auto result = ament_index_cpp::get_resource("packages", "rviz_rendering");
  set_resource_directory((result.resourcePath.value() / "share" / "rviz_rendering").string());
}

void
RenderSystem::setPluginDirectory()
{
  auto result = ament_index_cpp::get_resource("packages", "rviz_ogre_vendor");
#ifdef _WIN32
  set_ogre_plugin_directory(
    (result.resourcePath.value() / "opt" / "rviz_ogre_vendor" / "bin").string());
#else
  set_ogre_plugin_directory(
    (result.resourcePath.value() / "opt" / "rviz_ogre_vendor" / "lib" / "OGRE").string());
#endif
}

void
RenderSystem::setupResources()
{
  std::string rviz_path = get_resource_directory();
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media", "FileSystem", "rviz_rendering");
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/textures", "FileSystem", "rviz_rendering");
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/fonts", "FileSystem", "rviz_rendering");
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/fonts/liberation-sans", "FileSystem", "rviz_rendering");
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/models", "FileSystem", "rviz_rendering");
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/materials", "FileSystem", "rviz_rendering");
#ifndef __APPLE__  
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/materials/scripts", "FileSystem", "rviz_rendering");
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/materials/glsl120", "FileSystem", "rviz_rendering");
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/materials/glsl120/include", "FileSystem", "rviz_rendering");
  Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
    rviz_path + "/ogre_media/materials/glsl120/nogp", "FileSystem", "rviz_rendering");
  // Add resources that depend on a specific glsl version.
  // Unfortunately, Ogre doesn't have a notion of glsl versions so we can't go
  // the 'official' way of defining multiple schemes per material and let Ogre
  // decide which one to use.
  if (getGlslVersion() >= 120) {
    Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
      rviz_path + "/ogre_media/materials/scripts120", "FileSystem", "rviz_rendering");
  } else {
    std::string s =
      "Your graphics driver does not support OpenGL 2.1. "
      "Please enable software rendering before running RViz "
      "(e.g. type 'export LIBGL_ALWAYS_SOFTWARE=1').";
    RVIZ_RENDERING_LOG_ERROR(s);
    throw std::runtime_error(s);
  }
#endif
  
  addAdditionalResourcesFromAmentIndex();
  MaterialManager::createDefaultMaterials();
}

void RenderSystem::addAdditionalResourcesFromAmentIndex() const
{
  const std::string RVIZ_OGRE_MEDIA_RESOURCE_NAME = "rviz_ogre_media_exports";
  std::map<std::string,
    std::filesystem::path> resource_locations = ament_index_cpp::get_resources_by_name(
    RVIZ_OGRE_MEDIA_RESOURCE_NAME);
  for (auto resource : resource_locations) {
    auto result = ament_index_cpp::get_resource(RVIZ_OGRE_MEDIA_RESOURCE_NAME, resource.first);
    if (result.resourcePath != std::nullopt) {
      std::vector<std::string> filenames =
        string_helper::splitStringIntoTrimmedItems(result.contents, '\n');
      for (const auto & line : filenames) {
        std::string resource_path = (result.resourcePath.value() / "share" / line).string();
        if (!QDir(QString::fromStdString(resource_path)).exists()) {
          RVIZ_RENDERING_LOG_WARNING_STREAM("Could not find folder " << resource_path);
        }
        Ogre::ResourceGroupManager::getSingleton().addResourceLocation(
          resource_path, "FileSystem", "rviz_rendering");
      }
    }
  }
}

// On Intel graphics chips under X11, there sometimes comes a
// BadDrawable error during Ogre render window creation.  It is not
// consistent, happens sometimes but not always.  Underlying problem
// seems to be a driver bug.  My workaround here is to notice when
// that specific BadDrawable error happens on request 136 minor 3
// (which is what the problem looks like when it happens) and just try
// over and over again until it works (or until 100 failures, which
// makes it seem like it is a different bug).
static bool x_baddrawable_error = false;
#ifdef __linux__
static int (* old_error_handler)(Display *, XErrorEvent *);
int checkBadDrawable(Display * display, XErrorEvent * error)
{
  if (error->error_code == BadDrawable &&
    error->request_code == 136 &&
    error->minor_code == 3)
  {
    x_baddrawable_error = true;
    return 0;
  } else {
    // If the error does not exactly match the one from the driver bug,
    // handle it the normal way so we see it.
    return old_error_handler(display, error);
  }
}
#endif  // __linux__

Ogre::RenderWindow *
RenderSystem::makeRenderWindow(
  WindowIDType window_id,
  unsigned int width,
  unsigned int height,
  double pixel_ratio)
{
  static int window_counter = 0;  // Every RenderWindow needs a unique name, oy.

  Ogre::NameValuePairList params;
  Ogre::RenderWindow * window = nullptr;

  params["currentGLContext"] = Ogre::String("false");

  if (window_id != 0) {
    params["externalWindowHandle"] = Ogre::StringConverter::toString(window_id);
  }
  params["parentWindowHandle"] = Ogre::StringConverter::toString(window_id);

  // Scale rendering window correctly on Windows
  params["left"] = std::to_string(0);
  params["top"] = std::to_string(0);

  // Hide dummy window borders on Windows
  if (width <= 1) {
    params["border"] = "none";
  }

  // Enable antialiasing
  if (use_anti_aliasing_) {
    params["FSAA"] = "4";
  }

  // The parameter 'contentScalingFactor' is declared iOS specific, therefore useless at the moment.
  params["contentScalingFactor"] = std::to_string(pixel_ratio);

  std::ostringstream stream;
  stream << "OgreWindow(" << window_counter++ << ")";


  // don't bother trying stereo if Ogre does not support it.
#if !OGRE_STEREO_ENABLE
  force_no_stereo_ = true;
#endif

  // attempt to create a stereo window
  bool is_stereo = false;
  if (!force_no_stereo_) {
    params["stereoMode"] = "Frame Sequential";
    window = tryMakeRenderWindow(stream.str(), width, height, &params, 100);
    params.erase("stereoMode");

    if (window) {
#if OGRE_STEREO_ENABLE
      is_stereo = window->isStereoEnabled();
#endif
      if (!is_stereo) {
        // Created a non-stereo window.  Discard it and try again (below)
        // without the stereo parameter.
        ogre_root_->detachRenderTarget(window);
        window->destroy();
        window = nullptr;
        stream << "x";
        is_stereo = false;
      }
    }
  }

  if (window == nullptr) {
    window = tryMakeRenderWindow(stream.str(), width, height, &params, 2);
  }

  if (window == nullptr) {
    const char * msg = "Unable to create the rendering window after 2 tries";
    RVIZ_RENDERING_LOG_ERROR(msg);
    throw std::runtime_error(msg);
  }

#ifdef __APPLE__  
  static bool init = true;
  if (init) {
    setupResources();
    Ogre::ResourceGroupManager::getSingleton().initialiseAllResourceGroups();
    setupShaderGenerator();
    if (!useMetalRenderSystem()) {
      Ogre::RTShader::ShaderGenerator::getSingleton().setTargetLanguage("glsl");
    }
    auto& materialManager = Ogre::MaterialManager::getSingleton();
    materialManager.setActiveScheme(Ogre::RTShader::ShaderGenerator::DEFAULT_SCHEME_NAME);
    init = false;
  }
#endif
  
  // Hide dummy window immediately on Windows
  if (width <= 1) {
    window->setHidden(true);
  } else {
    window->setVisible(true);
  }

  stereo_supported_ = is_stereo;

  RVIZ_RENDERING_LOG_INFO_STREAM(
    "Stereo is " << (stereo_supported_ ? "SUPPORTED" : "NOT SUPPORTED"));

  return window;
}

Ogre::RenderWindow *
RenderSystem::tryMakeRenderWindow(
  const std::string & name,
  unsigned int width,
  unsigned int height,
  const Ogre::NameValuePairList * params,
  int max_attempts)
{
  Ogre::RenderWindow * window = nullptr;
  int attempts = 0;

#ifdef __linux___
  old_error_handler = XSetErrorHandler(&checkBadDrawable);
#endif

  while (window == nullptr && attempts++ < max_attempts) {
    try {
      window = ogre_root_->createRenderWindow(name, width, height, false, params);

      // If the driver bug happened, tell Ogre we are done with that
      // window and then try again.
      if (x_baddrawable_error) {
        ogre_root_->detachRenderTarget(window);
        window = nullptr;
        x_baddrawable_error = false;
      }
    } catch (const std::exception & ex) {
      RVIZ_RENDERING_LOG_ERROR_STREAM(
        "rviz::RenderSystem: error creating render window: " << ex.what());
      window = nullptr;
    }
  }

#ifdef __linux___
  XSetErrorHandler(old_error_handler);
#endif

  if (window && attempts > 1) {
    RVIZ_RENDERING_LOG_INFO_STREAM("Created render window after " << attempts << " attempts.");
  }

  return window;
}

}  // namespace rviz_rendering
