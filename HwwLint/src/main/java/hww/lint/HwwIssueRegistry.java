package hww.lint;

import com.android.tools.lint.client.api.IssueRegistry;
import com.android.tools.lint.client.api.Vendor;
import com.android.tools.lint.detector.api.ApiKt;
import com.android.tools.lint.detector.api.Issue;

import java.util.Collections;
import java.util.List;

/** The list of HWW's lint rules, which lint finds through this module's jar. */
public final class HwwIssueRegistry extends IssueRegistry {
    @Override
    public List<Issue> getIssues() {
        return Collections.singletonList(DroppedCommandDetector.ISSUE);
    }

    @Override
    public int getApi() {
        return ApiKt.CURRENT_API;
    }

    @Override
    public int getMinApi() {
        return 8;   // the oldest lint these rules would still load in
    }

    @Override
    public Vendor getVendor() {
        return new Vendor("HWW", "hww", null, null);
    }
}
