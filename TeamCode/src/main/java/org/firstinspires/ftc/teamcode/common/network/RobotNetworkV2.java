package org.firstinspires.ftc.teamcode.common.network;

import android.content.Context;
import org.firstinspires.ftc.teamcode.common.Globals;
import android.util.Log;

import org.firstinspires.ftc.teamcode.common.network.http.PemTls;
import org.firstinspires.ftc.teamcode.common.network.http.RobotHttpServer;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.security.GeneralSecurityException;

/**
 * Hardware-free composition root for the new network stack.
 *
 * <p>OpModes publish {@link #runtime} and {@link #execution}, and may attach a
 * {@link #commandDispatcher} sink to accept remote commands.</p>
 */
public final class RobotNetworkV2 {
    private static final String TAG = "RobotNetworkV2";
    public static final int DEFAULT_PORT = 8888;
    public static final int HTTPS_PORT = 8889;
    private static final String ASSET_DIR = "ftc_cert";

    public final SessionLease session = new SessionLease();
    public final RouteStore routes;
    public final ExecutionStateStore execution = new ExecutionStateStore();
    public final RobotRuntimeStore runtime = new RobotRuntimeStore();
    /** Fed by {@code ApiTelemetry}; served as /telemetry and the SSE telemetry/log events. */
    public final TelemetryStore telemetry = new TelemetryStore();
    public final CommandCatalog commands = new CommandCatalog();
    public final AutoConfigRegistry tuning = new AutoConfigRegistry(Globals.class);
    public final OpModeLifecycleService opModes = new OpModeLifecycleService();
    /** An OpMode that runs remote commands attaches a sink here while it is RUNNING. */
    public final CommandDispatcher commandDispatcher = new CommandDispatcher();

    private final RobotHttpServer server;

    public RobotNetworkV2(Context context) {
        this(context, DEFAULT_PORT);
    }

    public RobotNetworkV2(Context context, int port) {
        routes = new RouteStore(context);
        try {
            commands.publish(SubsystemCommandBinding.subsystemCommands().descriptors());
        } catch (RuntimeException | LinkageError e) {
            Log.e(TAG, "Failed to publish subsystem commands", e);
        }
        RobotApiRouter router = new RobotApiRouter(
                session, routes, execution, runtime, commands, opModes, commandDispatcher,
                telemetry, tuning);
        server = new RobotHttpServer(port, router);
        enableTlsIfCertificateBundled(context);
    }

    /**
     * HTTPS is optional: the certificate is bundled into the APK by the fetchCert Gradle task.
     * When bundled, it is also cached in app-private storage so later installs built without a
     * certificate (e.g. from another offline machine) can keep serving HTTPS. If neither is
     * available or usable, the robot keeps serving plain HTTP.
     */
    private void enableTlsIfCertificateBundled(Context context) {
        if (tryEnableTlsFromAssets(context)) {
            return;
        }
        tryEnableTlsFromCache(context);
    }

    private boolean tryEnableTlsFromAssets(Context context) {
        try {
            String chain = readAsset(context, ASSET_DIR + "/fullchain.pem");
            String key = readAsset(context, ASSET_DIR + "/privkey.pem");
            PemTls.Material material = PemTls.load(chain, key);
            server.enableTls(HTTPS_PORT, material.context);
            cacheCertificate(context, chain, key);
            Log.i(TAG, "HTTPS enabled on port " + HTTPS_PORT + " (source=apk), certificate "
                    + material.leaf.getSubjectX500Principal().getName()
                    + " valid until " + material.leaf.getNotAfter());
            return true;
        } catch (FileNotFoundException e) {
            return false;
        } catch (IOException | GeneralSecurityException | RuntimeException e) {
            Log.e(TAG, "Bundled TLS certificate is unusable; checking device cache", e);
            return false;
        }
    }

    private void tryEnableTlsFromCache(Context context) {
        File filesDir = context.getFilesDir();
        if (filesDir == null) {
            Log.w(TAG, "No bundled TLS certificate (" + ASSET_DIR + "); HTTPS disabled");
            return;
        }
        File cacheDir = new File(filesDir, ASSET_DIR);
        File chainFile = new File(cacheDir, "fullchain.pem");
        File keyFile = new File(cacheDir, "privkey.pem");
        if (!chainFile.isFile() || !keyFile.isFile()) {
            Log.w(TAG, "No bundled or cached TLS certificate (" + ASSET_DIR + "); HTTPS disabled");
            return;
        }
        try {
            String chain = readFile(chainFile);
            String key = readFile(keyFile);
            PemTls.Material material = PemTls.load(chain, key);
            server.enableTls(HTTPS_PORT, material.context);
            Log.i(TAG, "HTTPS enabled on port " + HTTPS_PORT + " (source=device-cache), certificate "
                    + material.leaf.getSubjectX500Principal().getName()
                    + " valid until " + material.leaf.getNotAfter());
        } catch (IOException | GeneralSecurityException | RuntimeException e) {
            Log.e(TAG, "Cached TLS certificate is unusable; HTTPS disabled", e);
        }
    }

    private static void cacheCertificate(Context context, String chain, String key) {
        try {
            File filesDir = context.getFilesDir();
            if (filesDir == null) return;
            File cacheDir = new File(filesDir, ASSET_DIR);
            if (!cacheDir.isDirectory() && !cacheDir.mkdirs()) {
                Log.w(TAG, "Failed to create TLS cache directory: " + cacheDir);
                return;
            }
            writeAtomically(new File(cacheDir, "fullchain.pem"), chain);
            writeAtomically(new File(cacheDir, "privkey.pem"), key);
        } catch (IOException | RuntimeException e) {
            Log.w(TAG, "Failed to update device TLS certificate cache", e);
        }
    }

    private static void writeAtomically(File target, String content) throws IOException {
        File temp = new File(target.getParentFile(), target.getName() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(temp)) {
            out.write(content.getBytes(StandardCharsets.UTF_8));
            out.getFD().sync();
        }
        if (!temp.renameTo(target)) {
            // Fallback if target cannot be replaced directly
            if (target.exists() && !target.delete()) {
                temp.delete();
                throw new IOException("Failed to replace " + target);
            }
            if (!temp.renameTo(target)) {
                temp.delete();
                throw new IOException("Failed to rename " + temp + " to " + target);
            }
        }
    }

    private static String readAsset(Context context, String path) throws IOException {
        try (InputStream in = context.getAssets().open(path)) {
            return readAllUtf8(in);
        }
    }

    private static String readFile(File file) throws IOException {
        try (InputStream in = new FileInputStream(file)) {
            return readAllUtf8(in);
        }
    }

    private static String readAllUtf8(InputStream in) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        byte[] buffer = new byte[4096];
        int n;
        while ((n = in.read(buffer)) > 0) out.write(buffer, 0, n);
        return new String(out.toByteArray(), StandardCharsets.UTF_8);
    }

    public void start() throws IOException {
        server.start();
    }

    public void stop() {
        server.stop();
    }

    public boolean isRunning() {
        return server.isRunning();
    }
}
