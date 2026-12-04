
package artisynth.models.jawTongue;

import java.awt.Color;

import java.io.File;

import java.io.IOException;

import artisynth.core.femmodels.FemNode3d;

import artisynth.core.femmodels.MuscleBundle;

import artisynth.core.inverse.InverseManager;

import artisynth.core.inverse.InverseManager.ProbeID;

import artisynth.core.inverse.TargetPoint;

import artisynth.core.inverse.TrackingController;

import artisynth.core.probes.NumericInputProbe;

import artisynth.core.probes.NumericOutputProbe;

import artisynth.core.probes.TracingProbe;

import artisynth.core.util.ArtisynthPath;

import artisynth.core.workspace.DriverInterface;

import maspack.interpolation.Interpolation;

import maspack.render.RenderProps;

/**
 * Inverse simulation of the jaw/tongue model.
 *
 * Setup (controller, target, probe objects) is done in build(). The probes
 * are only ADDED to the model in attach(), because
 * BadinJawHyoidTongue.attach() calls removeAllInputProbes() and
 * removeAllOutputProbes(), which would wipe anything added in build().
 */

public class InverseJawTongue extends BadinJawHyoidTongue {

   protected static final double START_TIME = 0.0;
   protected static final double STOP_TIME = 0.1;
   protected static final double DISPLACEMENT = 2.0;

   protected TrackingController tcon;
   protected TargetPoint target;
   protected FemNode3d probeNode;

   protected NumericInputProbe targetProbe;
   protected NumericOutputProbe excitationProbe;
   protected NumericOutputProbe positionProbe;

   protected File workingDir;

   @Override
   public void build(String[] args) throws IOException {

      super.build(args);

      workingDir = new File(
         ArtisynthPath.getSrcRelativePath(
            InverseJawTongue.class, "inverseData"));

      if (!workingDir.exists()) {
         System.out.println("Creating inverseData directory.");
         workingDir.mkdirs();
      }

      ArtisynthPath.setWorkingFolder(workingDir);

      tcon = new TrackingController(myJawModel, "tcon");
      addController(tcon);

      MuscleBundle slBundle = null;

      for (MuscleBundle bundle : tongue.getMuscleBundles()) {
         if ("SL".equals(bundle.getName())) {
            slBundle = bundle;
            tcon.addExciter(slBundle);
            break;
         }
      }

      if (slBundle == null) {
         System.err.println("Could not find SL muscle bundle");
         return;
      }

      probeNode = null;

      for (int i = tongue.getNodes().size() - 1; i >= 0; i--) {
         FemNode3d node = tongue.getNode(i);
         if (node.isDynamic()) {
            probeNode = node;
            break;
         }
      }

      if (probeNode == null) {
         System.err.println("Could not find dynamic tongue node");
         return;
      }

      target = tcon.addPointTarget(probeNode);

      tcon.setL2Regularization(0.01);

      tcon.setProbeDuration(STOP_TIME);

      double x0 = probeNode.getPosition().x;
      double y0 = probeNode.getPosition().y;
      double z0 = probeNode.getPosition().z;

      targetProbe =
         new NumericInputProbe(
            target, "position", START_TIME, STOP_TIME);

      targetProbe.setName("target positions");

      targetProbe.addData(
         new double[] {
            x0, y0, z0,
            x0 + DISPLACEMENT, y0, z0
         },
         STOP_TIME/2);

      targetProbe.setInterpolationOrder(Interpolation.Order.Linear);

      excitationProbe =
         InverseManager.createOutputProbe(
            tcon,
            ProbeID.COMPUTED_EXCITATIONS,
            null,
            START_TIME,
            STOP_TIME,
            -1);

      excitationProbe.setName("excitations");

      positionProbe =
         new NumericOutputProbe(
            probeNode, "position", null, 0.001);

      positionProbe.setName("tongue node positions");

      positionProbe.setStartStopTimes(START_TIME, STOP_TIME);

      System.out.println(
         "Working directory: " + workingDir.getAbsolutePath());
   }

   @Override
   public void attach(DriverInterface driver) {

      super.attach(driver);

      if (workingDir != null) {
         ArtisynthPath.setWorkingFolder(workingDir);
      }

      if (targetProbe == null) {
         System.err.println(
            "Probes were not created; check build() output for errors");
         return;
      }

      if (!getInputProbes().contains(targetProbe)) {
         addInputProbe(targetProbe);
      }

      if (!getOutputProbes().contains(excitationProbe)) {
         addOutputProbe(excitationProbe);               
      }
      

      if (!getOutputProbes().contains(positionProbe)) {
         addOutputProbe(positionProbe);
      }
   }
}
