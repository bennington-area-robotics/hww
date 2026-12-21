package hww.checks;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import javax.annotation.processing.Processor;
import javax.tools.Diagnostic;
import javax.tools.DiagnosticCollector;
import javax.tools.JavaCompiler;
import javax.tools.JavaFileObject;
import javax.tools.SimpleJavaFileObject;
import javax.tools.StandardJavaFileManager;
import javax.tools.ToolProvider;
import java.io.IOException;
import java.net.URI;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.stream.Collectors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class HwwChecksTest {
    @TempDir
    Path outputDir;

    @Test
    void droppedCommandCheckReportsLambdasAndReferencesMakingCommands() throws IOException {
        JavaFileObject action = source("dev/cjomaa/hww/commands/Action.java",
                "package dev.cjomaa.hww.commands;\n"
                        + "@FunctionalInterface public interface Action { void run(); }\n");
        JavaFileObject command = source("dev/cjomaa/hww/commands/Command.java",
                "package dev.cjomaa.hww.commands;\n"
                        + "public interface Command extends Action { @Override default void run() {} }\n");
        JavaFileObject sample = source("org/firstinspires/ftc/teamcode/Sample.java",
                "package org.firstinspires.ftc.teamcode;\n"
                        + "import dev.cjomaa.hww.commands.Action;\n"
                        + "import dev.cjomaa.hww.commands.Command;\n"
                        + "import java.util.function.Supplier;\n"
                        + "public class Sample {\n"
                        + "    static Command move() { return new Command() {}; }\n"
                        + "    static void stop() {}\n"
                        + "    static void accept(Action a) {}\n"
                        + "    Command kept;\n"
                        + "    void test(Supplier<Command> supplier) {\n"
                        + "        accept(() -> move());\n"          // line 11: ERROR
                        + "        accept(Sample::move);\n"          // line 12: ERROR
                        + "        accept(supplier::get);\n"         // line 13: ERROR
                        + "        accept(move());\n"                // line 14: OK
                        + "        accept(Sample::stop);\n"          // line 15: OK
                        + "        accept(() -> kept = move());\n"   // line 16: OK
                        + "    }\n"
                        + "}\n");

        List<Diagnostic<? extends JavaFileObject>> errors = compileWith(
                new DroppedCommandCheck(), Arrays.asList(action, command, sample));

        List<Long> lines = errors.stream()
                .map(Diagnostic::getLineNumber)
                .collect(Collectors.toList());
        assertEquals(Arrays.asList(11L, 12L, 13L), lines,
                () -> "Unexpected diagnostics: " + format(errors));
        for (Diagnostic<? extends JavaFileObject> error : errors) {
            assertTrue(error.getMessage(Locale.US).contains("makes a command, but nothing runs it"));
        }
    }

    @Test
    void usedBeforeInitCheckReportsConstructionReadsAndAllowsLambdas() throws IOException {
        JavaFileObject opModeCore = source("dev/cjomaa/hww/core/OpModeCore.java",
                "package dev.cjomaa.hww.core;\n"
                        + "public abstract class OpModeCore {\n"
                        + "    protected Object hardware;\n"
                        + "    protected Object display;\n"
                        + "    protected Object robot;\n"
                        + "    protected Object gamepad1;\n"
                        + "    protected void onInitialize() {}\n"
                        + "}\n");
        JavaFileObject sample = source("org/firstinspires/ftc/teamcode/MyOp.java",
                "package org.firstinspires.ftc.teamcode;\n"
                        + "import dev.cjomaa.hww.core.OpModeCore;\n"
                        + "import java.util.function.Supplier;\n"
                        + "public class MyOp extends OpModeCore {\n"
                        + "    Object badField = hardware.toString();\n"          // line 5: ERROR
                        + "    Supplier<String> okLambda = () -> robot.toString();\n" // line 6: OK
                        + "    MyOp() {\n"
                        + "        Object x = display.toString();\n"              // line 8: ERROR
                        + "    }\n"
                        + "    @Override protected void onInitialize() {\n"
                        + "        Object ok = hardware.toString();\n"            // line 11: OK
                        + "    }\n"
                        + "}\n");

        List<Diagnostic<? extends JavaFileObject>> errors = compileWith(
                new UsedBeforeInitCheck(), Arrays.asList(opModeCore, sample));

        List<Long> lines = errors.stream()
                .map(Diagnostic::getLineNumber)
                .collect(Collectors.toList());
        assertEquals(Arrays.asList(5L, 8L), lines,
                () -> "Unexpected diagnostics: " + format(errors));
        assertTrue(errors.get(0).getMessage(Locale.US).contains("hardware is null until INIT."));
        assertTrue(errors.get(1).getMessage(Locale.US).contains("display is null until INIT."));
    }

    private List<Diagnostic<? extends JavaFileObject>> compileWith(
            Processor processor, List<JavaFileObject> units) throws IOException {
        JavaCompiler compiler = ToolProvider.getSystemJavaCompiler();
        assertNotNull(compiler, "JDK compiler must be available to run HwwChecks tests");
        DiagnosticCollector<JavaFileObject> diagnostics = new DiagnosticCollector<>();
        try (StandardJavaFileManager fileManager = compiler.getStandardFileManager(diagnostics, Locale.US, null)) {
            List<String> options = Arrays.asList("-d", outputDir.toString());
            JavaCompiler.CompilationTask task = compiler.getTask(
                    null, fileManager, diagnostics, options, null, units);
            task.setProcessors(Collections.singletonList(processor));
            assertFalse(task.call(), "Expected compilation to fail with check errors");
        }
        return diagnostics.getDiagnostics().stream()
                .filter(d -> d.getKind() == Diagnostic.Kind.ERROR)
                .collect(Collectors.toList());
    }

    private static JavaFileObject source(String path, String content) {
        return new SimpleJavaFileObject(URI.create("string:///" + path), JavaFileObject.Kind.SOURCE) {
            @Override
            public CharSequence getCharContent(boolean ignoreEncodingErrors) {
                return content;
            }
        };
    }

    private static String format(List<Diagnostic<? extends JavaFileObject>> diagnostics) {
        return diagnostics.stream()
                .map(d -> "line " + d.getLineNumber() + ": " + d.getMessage(Locale.US))
                .collect(Collectors.joining("; "));
    }
}
