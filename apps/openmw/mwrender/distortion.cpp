#include "distortion.hpp"

#include <osg/FrameBufferObject>

#include "postprocessor.hpp"

namespace MWRender
{
    void DistortionCallback::drawImplementation(
        osgUtil::RenderBin* bin, osg::RenderInfo& renderInfo, osgUtil::RenderLeaf*& previous)
    {
        osg::State* state = renderInfo.getState();
        if (!state || !state->getFrameStamp() || !renderInfo.getCurrentCamera())
            return;
        unsigned frameId = state->getFrameStamp()->getFrameNumber() % 2;

        PostProcessor* postProcessor = dynamic_cast<PostProcessor*>(renderInfo.getCurrentCamera()->getUserData());

        if (!postProcessor || bin->getStage()->getFrameBufferObject() != postProcessor->getPrimaryFbo(frameId))
            return;

        osg::ref_ptr<osg::FrameBufferObject> fbo;
        osg::ref_ptr<osg::FrameBufferObject> origFbo;
        if (!mFBO[frameId].lock(fbo) || !mOriginalFBO[frameId].lock(origFbo))
            return;

        const osg::Texture* tex
            = fbo->getAttachment(osg::FrameBufferObject::BufferComponent::COLOR_BUFFER0).getTexture();
        const osg::Texture* origTex
            = origFbo->getAttachment(osg::FrameBufferObject::BufferComponent::COLOR_BUFFER0).getTexture();
        if (!tex || !origTex)
            return;

        fbo->apply(*state);

        GLfloat prevClearColor[4] = { 0.f, 0.f, 0.f, 0.f };
        glGetFloatv(GL_COLOR_CLEAR_VALUE, prevClearColor);
        const GLboolean prevScissor = glIsEnabled(GL_SCISSOR_TEST);
        if (prevScissor)
            glDisable(GL_SCISSOR_TEST);

        glViewport(0, 0, tex->getTextureWidth(), tex->getTextureHeight());
        glClearColor(0.0, 0.0, 0.0, 1.0);
        glColorMask(true, true, true, true);
        state->haveAppliedAttribute(osg::StateAttribute::Type::COLORMASK);
        glClear(GL_COLOR_BUFFER_BIT);
        glClearColor(prevClearColor[0], prevClearColor[1], prevClearColor[2], prevClearColor[3]);
        if (prevScissor)
            glEnable(GL_SCISSOR_TEST);

        bin->drawImplementation(renderInfo, previous);

        glViewport(0, 0, origTex->getTextureWidth(), origTex->getTextureHeight());
        state->haveAppliedAttribute(osg::StateAttribute::VIEWPORT);
        origFbo->apply(*state);
    }
}
